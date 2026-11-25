using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// One work item of a layer's analysis: a batch of one region's analysis points, taken through the stages of the
/// analysis one after another, each filling in the points' cantilevers further - see Run. Safe to run concurrently
/// for disjoint batches of a region: each point's contour index is unique within it.
/// </summary>
internal sealed class PointBatchAnalysis
{
    private readonly List<AnalysisPoint> _points;
    private readonly List<ContourPoint> _contourPoints;
    private readonly LayerRegion _region;
    private readonly StabilityAnalysisSettings _settings;
    private readonly CantileverModel _cantileverModel;
    private readonly LayerProbe _layerProbe;
    private readonly IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> _savedFields;
    private readonly PerformanceProfile _profile;
    private long _lapStart;

    // Each point's own contour, and where a line from the point, or from anywhere, leaves its convex hull - set by
    // WalkRays.
    private List<Path64> _contourPaths = null!;
    private Func<int, double, double> _convexHullExits = null!;
    private Func<int, Point64, double, double> _convexHullExitsFrom = null!;

    public PointBatchAnalysis(List<AnalysisPoint> points, List<ContourPoint> contourPoints, LayerRegion region,
        StabilityAnalysisSettings settings, CantileverModel cantileverModel, LayerProbe layerProbe,
        IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> savedFields, PerformanceProfile profile)
    {
        _points = points;
        _contourPoints = contourPoints;
        _region = region;
        _settings = settings;
        _cantileverModel = cantileverModel;
        _layerProbe = layerProbe;
        _savedFields = savedFields;
        _profile = profile;
    }

    /// <summary>Analyses the batch and writes each point's result into results, at its contour index.</summary>
    public void Run(PointResult[] results)
    {
        if (_points.Count == 0)
            return;

        _lapStart = System.Diagnostics.Stopwatch.GetTimestamp();
        var pointRays = _layerProbe.CastRays(_points.Select(t => t.Point).ToList(), _region, _settings.RayCount);
        Lap("  cast rays");
        _layerProbe.ResolveRampEndDepths(pointRays);
        Lap("  ramp ends");
        WalkRays(pointRays);
        Lap("  walk");
        var (switchOptions, switched) = SwitchOptionsOfNonDirectRays(pointRays);
        Lap("  anchor path switches");
        var spider = Spider(pointRays, switchOptions);
        SampleDepths(pointRays, switchOptions, switched, spider);
        Lap("  spider + depth profiles");
        ChooseSwitchOptions(pointRays, switchOptions, spider);
        Lap("  switch choice");
        var edgePoints = _points.Select(p => _contourPoints[p.ContourIndex].Point).ToList();
        var factorizedPointRays = _layerProbe.Factorize(spider, _region, _settings.RayCount, edgePoints);
        Lap("  factorize");
        WriteDeflections(factorizedPointRays, results);
        Lap("  deflection");
    }

    private void Lap(string stage)
    {
        _profile.AddThreadTime(stage, _lapStart);
        _lapStart = System.Diagnostics.Stopwatch.GetTimestamp();
    }

    private double ConvexHullExit(int k, double angle) => _contourPaths[k] == null ? 0 : _convexHullExits(k, angle);

    private double ConvexHullExitFrom(int k, Point64 from, double angle) => _contourPaths[k] == null ? 0 : _convexHullExitsFrom(k, from, angle);

    // Rays on a thin tilted wall pivot where the wall reaches its base, not at the wall's inner face. The walk also
    // tells how deep each ray really reaches, which picks the spider below; and where it runs on past the point's own
    // contour in the ray's direction, the cantilever only curls out to there.
    private void WalkRays(List<PointCantilevers> pointRays)
    {
        _contourPaths = new List<Path64>(_points.Count);
        for (int k = 0; k < _points.Count; k++)
        {
            var (contourPoint, inwardNormal) = _contourPoints[_points[k].ContourIndex];
            // a point inside the contour, with no inward normal, has the region's outer contour round it
            _contourPaths.Add(inwardNormal == default ? _region.ContourAndHoles[0]
                : CantileverGeometry.PathContaining(contourPoint, _region.ContourAndHoles));
        }
        _layerProbe.WalkRays(pointRays, _contourPaths, LayerProbe.RayWalkSliceStepMm);
    }

    // Where each ray short of probe depth can switch to a curved path, with the walks done: each switch is a copy of the
    // ray, a cantilever out to where it switches and on along its path. It curls as far as its own unidirectional walk
    // would have let it - see RayWalk.Finish - or out to its exit where it did not walk.
    private (Dictionary<Cantilever, List<Cantilever>>[] switchOptions, HashSet<Cantilever> switched) SwitchOptionsOfNonDirectRays(
        List<PointCantilevers> pointRays)
    {
        var switches = SwitchOptionSearch.FindSwitchOptionsOfNonDirectRays(pointRays, _layerProbe, _savedFields, _settings);
        _convexHullExits = CantileverGeometry.ConvexHullExits(pointRays, _contourPaths, StabilityAnalyser.MmPerClipperUnit);
        _convexHullExitsFrom = CantileverGeometry.ConvexHullExitsFrom(_contourPaths, StabilityAnalyser.MmPerClipperUnit);
        var switchOptions = new Dictionary<Cantilever, List<Cantilever>>[pointRays.Count];
        var switched = new HashSet<Cantilever>();
        for (int k = 0; k < pointRays.Count; k++)
        {
            switchOptions[k] = new Dictionary<Cantilever, List<Cantilever>>(ReferenceEqualityComparer.Instance);
            foreach (var (ray, options) in switches[k])
                switchOptions[k][ray] = options.Select(w =>
                {
                    var option = ray.Copy();
                    CurvedPathSwitch.SwitchToCurvedPath(option, w.at, w.depth, w.path, _layerProbe.ProbeDepth, ConvexHullExit(k, ray.Angle));
                    CurvedPathSwitch.SetSwitchAndPathAnchor(option, pointRays[k].AnalysisPoint, ray.Angle, w.at, w.field, _settings.CurvedPathFieldCellSizeMm);
                    switched.Add(option);
                    return option;
                }).ToList();
            // Nothing reaches probe depth, and nothing is switched: the point itself switched to its own curved path -
            // see SwitchFromPoint.
            if (switchOptions[k].Count == 0 && CurvedPathSwitch.SwitchFromPoint(pointRays[k], _layerProbe, _savedFields[^1], _settings,
                    o => ConvexHullExit(k, o)) is var (own, fromPoint))
            {
                switchOptions[k][own] = new List<Cantilever> { fromPoint };
                switched.Add(fromPoint);
            }
        }
        return (switchOptions, switched);
    }

    // The spider: the rays reaching the deepest any ray of the point reaches, in the top layer or down a wall - probe
    // depth wherever a ray can switch, which a switched ray reaches.
    private List<PointCantilevers> Spider(List<PointCantilevers> pointRays, Dictionary<Cantilever, List<Cantilever>>[] switchOptions)
    {
        var spider = new List<PointCantilevers>(pointRays.Count);
        for (int k = 0; k < pointRays.Count; k++)
        {
            var result = pointRays[k];
            double deepest = result.Rays.Count > 0 ? result.Rays.Max(r => r.ReachedDepth) : result.DeepestBeforeLayerExit;
            if (switchOptions[k].Count > 0)
                deepest = Math.Max(deepest, _layerProbe.ProbeDepth);
            var cantileverRays = result.Rays.Where(r => r.ReachedDepth >= deepest - 1e-9);
            spider.Add(new PointCantilevers(cantileverRays.ToList(), result.AnalysisPoint, result.DeepestBeforeLayerExit));
        }
        return spider;
    }

    // Where the depth under a cantilever falls back before its anchor - over a support or a rib under it - and then its
    // depth profile between tip and anchor, where the underside is curved rather than flat.
    private void SampleDepths(List<PointCantilevers> pointRays, Dictionary<Cantilever, List<Cantilever>>[] switchOptions,
        HashSet<Cantilever> switched, List<PointCantilevers> spider)
    {
        _layerProbe.FindDepthFalls(spider, switched);
        _layerProbe.SampleDepthProfiles(spider);
        _layerProbe.SampleDepthProfiles(switchOptions.Select((c, k) => new PointCantilevers(c.Values.SelectMany(o => o).ToList(),
            pointRays[k].AnalysisPoint, pointRays[k].DeepestBeforeLayerExit)).ToList());
    }

    // The switches chosen by the deflection they leave, on the cantilevers unfactorized: only the chosen are factorized
    // after. Each is aimed at its curved path anchor first, where its path runs on down a shell.
    private void ChooseSwitchOptions(List<PointCantilevers> pointRays, Dictionary<Cantilever, List<Cantilever>>[] switchOptions,
        List<PointCantilevers> spider)
    {
        var optionCantilevers = new SwitchOptionCantilevers(_layerProbe, _savedFields, _region, _settings);
        for (int k = 0; k < spider.Count; k++)
        {
            var (contourPoint, _) = _contourPoints[_points[k].ContourIndex];
            double offset = Math.Sqrt(Clipper.DistanceSqr(_points[k].Point, contourPoint)) * StabilityAnalyser.MmPerClipperUnit;
            var point = spider[k];
            var direct = SwitchOptionSearch.FindSwitchOptionsOfDirectRays(point, _layerProbe, _savedFields[^1], _settings, o => ConvexHullExit(k, o));
            int kk = k;
            (double[] stiffness, double[] load) Contribution(FactorizedCantilever r) =>
                _cantileverModel.Contribution(r, _settings, point.DeepestBeforeLayerExit, offset, _points[kk].Point, contourPoint);

            spider[k] = ChooseSwitchOptionsOfPoint(k, pointRays[k], switchOptions[k], point, direct, optionCantilevers, Contribution);
            AddOwnPathConnection(k, pointRays[k], spider, optionCantilevers, Contribution);
        }
    }

    private PointCantilevers ChooseSwitchOptionsOfPoint(int k, PointCantilevers pointRays, Dictionary<Cantilever, List<Cantilever>> switchOptions,
        PointCantilevers point, List<(int index, List<Cantilever> options)> direct, SwitchOptionCantilevers optionCantilevers,
        Func<FactorizedCantilever, (double[] stiffness, double[] load)> contribution)
    {
        // the switch options in the order of the point's rays, then the direct rays' switches; with switch options,
        // the spider so far holds only the direct rays
        var groups = new List<SwitchOptions>();
        var groupOf = new Dictionary<Cantilever, int>(ReferenceEqualityComparer.Instance);
        foreach (var ray in pointRays.Rays)
            if (switchOptions.TryGetValue(ray, out var options))
            {
                groupOf[ray] = groups.Count;
                groups.Add(new SwitchOptions(null, options));
            }
        foreach (var (index, options) in direct)
        {
            groupOf[point.Rays[index]] = groups.Count;
            groups.Add(new SwitchOptions(point.Rays[index], options));
        }
        groups = optionCantilevers.OptionsToCantilevers(groups, groupOf, pointRays.Rays, point, o => ConvexHullExit(k, o), contribution,
            r => CurvedPathSwitch.ReReadFromSwitchPoint(r, _layerProbe, _settings, (from, o) => ConvexHullExitFrom(k, from, o)));
        var inSpider = new HashSet<Cantilever>(point.Rays, ReferenceEqualityComparer.Instance);

        // a switched direct ray's switch comes after the point's own rays, as its alternative did before
        IEnumerable<Cantilever> Assemble(int[] choice)
        {
            foreach (var ray in pointRays.Rays)
            {
                if (!groupOf.TryGetValue(ray, out int g))
                {
                    if (inSpider.Contains(ray))
                        yield return ray;
                }
                else if (choice[g] == 0)
                {
                    if (groups[g].Unswitched != null)
                        yield return ray;
                }
                else if (groups[g].Unswitched == null)
                    yield return groups[g].Options[choice[g] - 1];
            }
            for (int g = 0; g < groups.Count; g++)
                if (groups[g].Unswitched != null && choice[g] > 0)
                    yield return groups[g].Options[choice[g] - 1];
        }

        var chosen = SwitchOptionChoice.ChooseSwitchOptionsByDeflection(groups, Assemble, contribution);
        var spider = new PointCantilevers(Assemble(chosen).ToList(), point.AnalysisPoint, point.DeepestBeforeLayerExit);
        foreach (var ray in spider.Rays)
            CurvedPathSwitch.ReReadFromSwitchPoint(ray, _layerProbe, _settings, (from, o) => ConvexHullExitFrom(k, from, o));
        return spider;
    }

    // The point's own curved path where the connections chosen are all much longer - see
    // StabilityAnalysisSettings.OwnPathConnectionFactor.
    private void AddOwnPathConnection(int k, PointCantilevers pointRays, List<PointCantilevers> spider,
        SwitchOptionCantilevers optionCantilevers, Func<FactorizedCantilever, (double[] stiffness, double[] load)> contribution)
    {
        var point = spider[k];
        if (point.Rays.Count > 0
            && CurvedPathSwitch.SwitchFromPoint(pointRays, _layerProbe, _savedFields[^1], _settings, o => ConvexHullExit(k, o), always: true) is var (own, fromPoint)
            && point.Rays.Min(SwitchOptionChoice.ConnectionLength) > _settings.OwnPathConnectionFactor * _savedFields[^1].CurvedPathAnchorDistanceNear(
                point.AnalysisPoint.X * StabilityAnalyser.MmPerClipperUnit, point.AnalysisPoint.Y * StabilityAnalyser.MmPerClipperUnit)
            && !SwitchOptionChoice.OwnPathLeavesRegion(point.AnalysisPoint, _savedFields, _layerProbe, _region, fromPoint))
        {
            _layerProbe.SampleDepthProfiles(new List<PointCantilevers> { new(new List<Cantilever> { fromPoint }, point.AnalysisPoint, point.DeepestBeforeLayerExit) });
            var single = optionCantilevers.OptionsToCantilevers(new List<SwitchOptions> { new(null, new List<Cantilever> { fromPoint }) },
                new Dictionary<Cantilever, int>(ReferenceEqualityComparer.Instance) { [own] = 0 }, pointRays.Rays,
                new PointCantilevers(new List<Cantilever>(), point.AnalysisPoint, point.DeepestBeforeLayerExit), o => ConvexHullExit(k, o), contribution,
                r => CurvedPathSwitch.ReReadFromSwitchPoint(r, _layerProbe, _settings, (from, o) => ConvexHullExitFrom(k, from, o)));
            if (single.Count > 0 && single[0].Options.Count > 0)
            {
                var added = single[0].Options[0];
                CurvedPathSwitch.ReReadFromSwitchPoint(added, _layerProbe, _settings, (from, o) => ConvexHullExitFrom(k, from, o));
                spider[k] = new PointCantilevers(point.Rays.Append(added).ToList(), point.AnalysisPoint, point.DeepestBeforeLayerExit);
            }
        }
    }

    private void WriteDeflections(List<FactorizedPointCantilevers> factorizedPointRays, PointResult[] results)
    {
        for (int k = 0; k < _points.Count; k++)
        {
            var (analysisPoint, i) = _points[k];
            var (contourPoint, inwardNormal) = _contourPoints[i];
            var factorizedRays = factorizedPointRays[k];

            var inset = Math.Sqrt(Clipper.DistanceSqr(analysisPoint, contourPoint)) * StabilityAnalyser.MmPerClipperUnit;
            double deflection = _cantileverModel.ComputeDeflection(factorizedRays, _settings, inset, contourPoint);

            // A point can come back with no cantilever rays at all - no direction reached a stable layer
            // within the ray cap - so there is nothing to take a minimum over. Note ComputeDeflection
            // returns 0 for an empty ray set (no stiffness, no load), which would label a completely
            // unsupported point as perfectly stable: the wrong direction for a threshold check. Report it
            // as "not evaluated" instead of inventing a stable result.
            double closestAnchorDistance;
            if (factorizedRays.Rays.Count > 0)
            {
                closestAnchorDistance = factorizedRays.Rays.Min(r => r.AnchorDistance);
            }
            else
            {
                closestAnchorDistance = double.NaN;
                deflection = double.NaN;
            }
            results[i] = PointResult.At(contourPoint, inwardNormal, deflection, closestAnchorDistance, _region.Index, i);
        }
    }
}
