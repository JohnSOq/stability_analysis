using Clipper2ZLib;

namespace StabilityAnalysis;

internal static class SwitchOptionSearch
{
    /// <summary>
    /// Adds the distances where a ray's support search lines cross a support to its own switch options, each with the
    /// ray's own depth there - but only one per support: a distance within a cell of the curved path field of one
    /// already there is the same support, seen by the ray itself or a neighbouring support search line, and is
    /// evaluated once.
    /// </summary>
    private static void AddSupportsBeside(List<(double distance, double depth)> candidates, List<double> distances,
        Func<double, double> depthAt, double cellMm)
    {
        foreach (double at in distances)
            if (!candidates.Exists(c => Math.Abs(c.distance - at) <= cellMm))
                candidates.Add((at, depthAt(at)));
    }

    /// <summary>
    /// For every ray of every point that does not reach probe depth itself - in the top layer or by its walk - the
    /// curved path that switches it, from where the ray ends. A walked ray ends where its walk did - at its first
    /// bend, or where the wall ran out - at depth D below the top layer: the path starts there, in the field of the
    /// layer at that height. That field was taken when its layer was the newest, so it reaches probe depth below that
    /// layer, up to D deeper than the top layer's: its distance is scaled by the share of its depth still to go down to
    /// the top layer's probe depth - (P - D) / P, half at D = P / 2, but 1 on a part not that tall, whose fields all
    /// reach down to its first layer - but only where the walk went deeper than the ray already was: a walk that only
    /// follows the part's side down to the depth the ray had ends at the part's outline, and its path would only lead
    /// back into the part, to the support the point's other rays stand on. Any other ray ends in the top layer: at
    /// every depth maximum before its exit - where it or one of its support search lines crosses a support, see
    /// LayerProbe.DepthMaximaAlong - with a path from there; at its exit the material only runs out, and a ray
    /// pointing back out of the part is deepest right at its start, which it does not rise into: no maximum. A ray that
    /// reaches probe depth itself keeps that connection, however much longer it is. Which of a ray's switches, if any,
    /// the point takes is decided once their cantilevers are known - see ChooseSwitchOptionsByDeflection. Per point,
    /// the rays with at least one switch, each with all of them and the field its path starts in.
    /// </summary>
    internal static List<(Cantilever ray, List<(double at, double depth, double path, CurvedPathAnchorDistanceField.SavedField field)> options)>[] FindSwitchOptionsOfNonDirectRays(
        List<PointCantilevers> pointRays, LayerProbe layerProbe, IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> fields, StabilityAnalysisSettings settings)
    {
        double deepest = layerProbe.ProbeDepth;
        var top = fields[^1];
        CurvedPathAnchorDistanceField.SavedField FieldAt(double height)
        {
            var best = top;
            foreach (var field in fields)
                if (Math.Abs(field.Height - height) < Math.Abs(best.Height - height))
                    best = field;
            return best;
        }
        var result = new List<(Cantilever, List<(double, double, double, CurvedPathAnchorDistanceField.SavedField)>)>[pointRays.Count];
        for (int k = 0; k < pointRays.Count; k++)
        {
            var switches = result[k] = new List<(Cantilever, List<(double, double, double, CurvedPathAnchorDistanceField.SavedField)>)>();
            var origin = pointRays[k].AnalysisPoint;
            float fromPoint = top.CurvedPathAnchorDistanceNear(origin.X * StabilityAnalyser.MmPerClipperUnit, origin.Y * StabilityAnalyser.MmPerClipperUnit);
            foreach (var ray in pointRays[k].Rays)
            {
                if (ray.ReachedDepth >= deepest - CantileverGeometry.SliceContactToleranceMm)
                    continue;
                var options = new List<(double, double, double, CurvedPathAnchorDistanceField.SavedField)>();
                (double x, double y) Along(double at) => ((origin.X + Math.Cos(ray.Angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit,
                    (origin.Y + Math.Sin(ray.Angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit);
                bool walked = !double.IsNaN(ray.WalkEndDepth) && ray.WalkSteps is { Length: > 0 };
                double exit = ray.LayerExitDistance;
                // The field a path starts in from a depth D below the top layer - the top layer's own at D = 0 - and
                // the share of its distance that counts: a lower layer's field was taken when that layer was the
                // newest, so it reaches probe depth below it, D deeper; the share still to go down to the top layer's
                // probe depth is (P - D) / P, but 1 on a part not that tall, whose fields all reach its first layer.
                (CurvedPathAnchorDistanceField.SavedField field, double still) FieldFrom(double depth)
                {
                    if (!(depth > 0))
                        return (top, 1);
                    var field = FieldAt(top.Height - depth);
                    double span = field.Height - field.BottomHeight, toGo = field.Height - (top.Height - deepest);
                    return (field, span > 0 ? Math.Clamp(toGo / span, 0, 1) : 0);
                }
                // The path from a point of the ray at a distance along it and a depth below the top layer.
                double PathAt(double at, double depth)
                {
                    var (field, still) = FieldFrom(depth);
                    var (x, y) = Along(at);
                    return field.CurvedPathAnchorDistanceNear(x, y) * still;
                }

                Func<double, double>? pastExit = walked
                    ? at => { var (x, y) = Along(at); return layerProbe.WallDepthAt(x, y, RayWalkDepthAt(ray.WalkSteps!, at),
                        LayerProbe.RayWalkSliceStepMm + CantileverGeometry.SliceContactToleranceMm); }
                    : null;
                var candidates = layerProbe.DepthMaximaAlong(origin, ray.Angle, exit, settings.CurvedPathFieldCellSizeMm, out var atExit,
                    pastExit: pastExit, endMm: ray.WalkEndDistance);
                AddSupportsBeside(candidates, layerProbe.SupportDistancesBeside(origin, ray.Angle, exit,
                    settings.CurvedPathFieldCellSizeMm, settings.RayCount, settings.SupportSearchLinesEachSide),
                    at => layerProbe.DepthAlong(origin, ray.Angle, at), settings.CurvedPathFieldCellSizeMm);
                foreach (var (at, depth) in candidates)
                {
                    if (depth <= 0)
                        continue;
                    if (at <= exit || !walked)
                    {
                        var (x, y) = Along(at);
                        double path = at + top.CurvedPathAnchorDistanceAt(x, y);
                        if (!double.IsPositiveInfinity(path))
                            options.Add((at, depth, path, top));
                    }
                    else
                    {
                        // on the wall: the cantilever is as deep there as the walk, the support under it is its path
                        double wallDepth = RayWalkDepthAt(ray.WalkSteps!, at);
                        double path = PathAt(at, wallDepth);
                        if (!double.IsPositiveInfinity(path))
                            options.Add((at, wallDepth, at + path, FieldFrom(wallDepth).field));
                    }
                }

                // The ray's end - where its walk ended, or its exit where it did not walk - under HeadsForAnchor: its
                // path against the one a step back the way the ray came, along the walk or the top layer.
                if (walked)
                {
                    double end = ray.WalkEndDistance, endDepth = ray.WalkEndDepth;
                    double path = PathAt(end, endDepth);
                    var walk = ray.WalkSteps!;
                    var (backAt, backDepth) = walk.Length >= 2 ? walk[^2] : (Math.Max(0, end - settings.CurvedPathFieldCellSizeMm), 0.0);
                    if (!double.IsPositiveInfinity(path) && HeadsForAnchor(path, path, PathAt(backAt, backDepth), fromPoint))
                        options.Add((end, endDepth, end + path, FieldFrom(endDepth).field));
                }
                else if (atExit is var (exitAt, exitDepth))
                {
                    var (sx, sy) = Along(exitAt);
                    float distance = top.CurvedPathAnchorDistanceAt(sx, sy);
                    if (!float.IsPositiveInfinity(distance) && HeadsForAnchor(distance, PathAt(exit, 0),
                            PathAt(Math.Max(0, exit - settings.CurvedPathFieldCellSizeMm), 0), fromPoint))
                        options.Add((exitAt, exitDepth, exitAt + distance, top));
                }
                if (options.Count > 0)
                    switches.Add((ray, options));
            }
        }
        return result;
    }

    /// <summary>
    /// Whether a ray switched from where it ends - its exit, or where its walk ended - heads for an anchor rather than
    /// away from one: the curved path anchor distance does not grow over the ray's last step to its end - along the top
    /// layer to its exit, or down the walk's last step - and the path from the switch is shorter than the analysis
    /// point's own. On a wedge held by pins on the side away from its edge, every ray toward the edge leads away from
    /// the pins and is not switched there.
    /// </summary>
    /// <param name="fromSwitch">The path's length from the switch, as the switch option takes it.</param>
    /// <param name="atEnd">The curved path anchor distance where the ray ends, and a step back the way it came.</param>
    /// <param name="fromPoint">The analysis point's curved path anchor distance; infinity where it floats free.</param>
    internal static bool HeadsForAnchor(double fromSwitch, double atEnd, double beforeEnd, float fromPoint) =>
        fromSwitch < fromPoint && !(atEnd > beforeEnd);

    // The depth of a walked wall at a distance along the ray: where the walk's pivot passed it, between the slices the
    // walk stepped onto; where the wall drops straight down there, the top of the drop.
    private static double RayWalkDepthAt((double Distance, double Depth)[] walk, double at)
    {
        for (int i = 0; i < walk.Length; i++)
            if (walk[i].Distance >= at - 1e-9)
            {
                if (i == 0 || walk[i].Distance <= walk[i - 1].Distance + 1e-9)
                    return walk[i].Depth;
                var (d0, z0) = walk[i - 1];
                return z0 + (walk[i].Depth - z0) * (at - d0) / (walk[i].Distance - d0);
            }
        return walk[^1].Depth;
    }

    /// <summary>
    /// Switches for direct rays. A direct ray keeps its connection, however long - but where the depth under it falls
    /// back before its anchor, something holds it up on the way: a support, a column, a rib reaching down. Every local
    /// depth maximum of the ray - the deepest stretch of each such bump, risen into along the ray and fallen from to
    /// material still there, see LayerProbe.FindDepthFalls - is a switch option: the ray switched to the curved path
    /// from the bump's start, as a ray not reaching probe depth is switched - see SwitchToCurvedPath. Each is one of
    /// the ray's options, taken or not by the deflection it leaves - see ChooseSwitchOptionsByDeflection. It keeps the
    /// anchor region the direct ray had - Cantilever.MaxAnchorRegionLength: the top layer between the support and the
    /// far anchor is not one with the support, and a thin wall under a long skin does not turn as the skin beyond it
    /// shrinks. Given the whole top layer out to the exit instead, 97mm against 40, a point on GMPPU went from 0.006 to
    /// 0.026. Returns, for every direct ray with any, its index and its switches.
    /// </summary>
    internal static List<(int index, List<Cantilever> options)> FindSwitchOptionsOfDirectRays(PointCantilevers spider, LayerProbe layerProbe,
        CurvedPathAnchorDistanceField.SavedField top, StabilityAnalysisSettings settings,
        Func<double, double> convexHullExit)
    {
        var result = new List<(int, List<Cantilever>)>();
        double probe = layerProbe.ProbeDepth;
        var origin = spider.AnalysisPoint;
        for (int r = 0; r < spider.Rays.Count; r++)
        {
            var ray = spider.Rays[r];
            if (ray.DepthSteps is not { } steps || ray.ReachedDepth < probe - CantileverGeometry.SliceContactToleranceMm)
                continue;
            var options = new List<Cantilever>();
            var candidates = new List<(double at, double depth)>();
            // a local maximum: risen into along the ray, and fallen from at the next step to material still there
            for (int j = 1; j + 1 < steps.Length; j++)
                if (steps[j - 1].Level > steps[j].Level && steps[j + 1].Level > steps[j].Level && layerProbe.LevelDepth(steps[j + 1].Level) > 0)
                    candidates.Add((steps[j].Distance, layerProbe.LevelDepth(steps[j].Level)));
            AddSupportsBeside(candidates, layerProbe.SupportDistancesBeside(origin, ray.Angle, ray.AnchorDistance,
                settings.CurvedPathFieldCellSizeMm, settings.RayCount, settings.SupportSearchLinesEachSide),
                at => layerProbe.DepthAlong(origin, ray.Angle, at), settings.CurvedPathFieldCellSizeMm);
            foreach (var (at, depth) in candidates)
            {
                if (at <= 0 || at >= ray.AnchorDistance || depth <= 0)
                    continue;
                double x = (origin.X + Math.Cos(ray.Angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit;
                double y = (origin.Y + Math.Sin(ray.Angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit;
                double distance = top.CurvedPathAnchorDistanceAt(x, y);
                if (double.IsPositiveInfinity(distance))
                    continue;
                var candidate = ray.Copy();
                candidate.MaxAnchorRegionLength = Math.Max(0, Math.Min(ray.MaxAnchorRegionLength, ray.LayerExitDistance - ray.AnchorDistance));
                CurvedPathSwitch.SwitchToCurvedPath(candidate, at, depth, at + distance, probe, convexHullExit(ray.Angle));
                CurvedPathSwitch.SetSwitchAndPathAnchor(candidate, origin, ray.Angle, at, top, settings.CurvedPathFieldCellSizeMm);
                layerProbe.SampleDepthProfiles(new List<PointCantilevers> { new(new List<Cantilever> { candidate }, origin, spider.DeepestBeforeLayerExit) });
                options.Add(candidate);
            }
            if (options.Count > 0)
                result.Add((r, options));
        }
        return result;
    }
}
