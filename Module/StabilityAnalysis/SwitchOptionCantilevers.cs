using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// A point's switch options aimed at their curved path anchors, one layer's worth: what decides, per option, whether
/// its cantilever turns from its ray to point from the analysis point A at its anchor E, and what it then looks like.
/// </summary>
internal sealed class SwitchOptionCantilevers
{
    private readonly LayerProbe _layerProbe;
    private readonly IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> _fields;
    private readonly LayerRegion _topLayer;
    private readonly StabilityAnalysisSettings _settings;

    // The deepest the material around a curved path anchor's cell reaches, by that cell, for the layer.
    private readonly Dictionary<(int, int), double> _depthAround = new();

    // OwnPartCovers by cell centre, for this instance's region: its points' paths run through the same cells, and each
    // test clips against the whole top layer - on a solid cone every path stays under it down to probe depth, which
    // took the analysis from 11s to 52s.
    private readonly Dictionary<(double, double), bool> _ownPartCovers = new();

    // ColumnBottom by path cell, for this instance's region: its options' paths run through the same cells, each read
    // nine times across the cell - on GMPPU 6.7 million cells for 490 thousand distinct, nine tenths of the run.
    private readonly Dictionary<(double depth, double x, double y), double> _columnBottom = new();

    public SwitchOptionCantilevers(LayerProbe grid, IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> fields, LayerRegion topLayer,
        StabilityAnalysisSettings settings)
    {
        _layerProbe = grid;
        _fields = fields;
        _topLayer = topLayer;
        _settings = settings;
    }

    /// <summary>
    /// The point's switch groups with their options aimed - see OptionToCantilever - and of options whose cantilevers
    /// take the same direction, within half the fan's step, only one: the same support seen from two rays, which would
    /// otherwise count twice. Of two such options of different rays, the one that alone leaves the lower
    /// deflection stays, of two alike the one turned least from its own ray - each weighed re-read from its switch,
    /// as it will stand: on their ramps to probe depth at E they are nearly alike, while S-E reads what lies under
    /// the line from their own switch on. On the DAP demo print the options of a point at the end of a flared fin,
    /// 2mm beside the fin's own wall, all aimed at one E down the fin, had ramps of 0.039-0.049; the one kept, its
    /// switch beside the fin, read 0.95 along the flare, where those whose switch lay on the fin read 0.04. An option
    /// within half a step of a direct ray other than its own goes where that ray alone leaves no higher deflection, the
    /// direction having its cantilever already; where the option is the better one, both stay. The option is judged
    /// there as it will stand, re-read from its switch: on its ramp to probe depth at E it came out stiffer than the
    /// ray beside it, re-read softer, and on the 2mm wide knee two such options beside the ray straight back took the
    /// point 7% above the ray alone. A direct ray running along a thin
    /// wall's flared top, over skin alone, otherwise stood for its direction while the switches beside it went down
    /// the wall: on the DAP demo print a point on such a fin read 13.2 instead of 0.047. Leaving the ray out instead
    /// took the solid and hollow cones' low points 2-5 points further from the FE. A ray short of probe depth with an
    /// option left is switched on one of them, never left out.
    /// </summary>
    /// <param name="rays">The point's rays, in the order their groups are aimed.</param>
    /// <param name="contribution">A cantilever's share of the point's system - see
    /// ChooseSwitchOptionsByDeflection.</param>
    /// <param name="reread">Re-reads an option from its switch - see CurvedPathSwitch.ReReadFromSwitchPoint.</param>
    public List<SwitchOptions> OptionsToCantilevers(List<SwitchOptions> groups, Dictionary<Cantilever, int> groupOf, IReadOnlyList<Cantilever> rays,
        PointCantilevers point, Func<double, double> convexHullExit, Func<FactorizedCantilever, (double[] stiffness, double[] load)> contribution,
        Action<Cantilever> reread)
    {
        var aimed = new Dictionary<int, List<Cantilever>>();
        var own = new Dictionary<int, double>();
        foreach (var ray in rays)
            if (groupOf.TryGetValue(ray, out int g) && !aimed.ContainsKey(g))
            {
                aimed[g] = groups[g].Options.Select(o => OptionToCantilever(o, point.AnalysisPoint, convexHullExit)).ToList();
                own[g] = ray.Angle;
            }

        double halfStep = Math.PI / _settings.RayCount;
        double Off(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, 2 * Math.PI));
        double Alone(Cantilever r)
        {
            var (k, f) = contribution(new FactorizedCantilever(r, 1));
            return CantileverModel.Solve3x3Symmetric(k, f);
        }
        var all = aimed.SelectMany(kv => kv.Value.Select(r => (g: kv.Key, r))).ToList();
        // options of different rays in the same direction are weighed as they will stand, re-read from their switch
        foreach (var (g1, r1) in all)
            if (all.Any(o => o.g != g1 && Off(r1.Angle, o.r.Angle) < halfStep))
                reread(r1);
        var alone = all.ToDictionary(a => a.r, a => Alone(a.r), ReferenceEqualityComparer.Instance);
        var drop = new HashSet<Cantilever>(ReferenceEqualityComparer.Instance);
        foreach (var (g1, r1) in all)
            foreach (var (g2, r2) in all)
            {
                if (g2 == g1 || Off(r1.Angle, r2.Angle) >= halfStep)
                    continue;
                if (alone[r2] != alone[r1])
                {
                    if (alone[r2] < alone[r1])
                    {
                        drop.Add(r1);
                        break;
                    }
                    continue;
                }
                double turned1 = Off(own[g1], r1.Angle), turned2 = Off(own[g2], r2.Angle);
                if (turned2 < turned1 || (turned2 == turned1 && g2 < g1))
                {
                    drop.Add(r1);
                    break;
                }
            }
        var aloneDirect = new Dictionary<Cantilever, double>(ReferenceEqualityComparer.Instance);
        double AloneDirect(Cantilever d) => aloneDirect.TryGetValue(d, out double w) ? w : aloneDirect[d] = Alone(d);
        foreach (var (g1, r1) in all)
        {
            var beside = point.Rays.Where(d => !ReferenceEquals(d, groups[g1].Unswitched)
                                               && Off(r1.Angle, d.Angle) < halfStep).ToList();
            if (beside.Count == 0)
                continue;
            reread(r1);
            double alone1 = Alone(r1);
            if (beside.Any(d => !(alone1 < AloneDirect(d))))
                drop.Add(r1);
        }

        return groups.Select((group, g) => new SwitchOptions(group.Unswitched,
            aimed[g].Where(r => !drop.Contains(r)).ToList(), group.Unswitched == null)).ToList();
    }

    /// <summary>
    /// A switch option as its cantilever: aimed from A at its curved path anchor E where its path runs on down a shell
    /// - without a gap at its end, see IsPinCase - its profile mapped onto A-E by how far each point has come toward E
    /// - see TowardAnchor - and its exit and curl end taken along A-E; otherwise as it is, along its own ray to the
    /// switch and on along its path - a pin, or a body the path curves round. One with E within a cell of A also stays
    /// as it is, and so does one whose path comes back toward A - see ComesBackToA. One left as it is whose path ends
    /// under the top layer with a gap - see IsPinCase - curls along the
    /// path out to where that gap begins - see FirstGap: up to there the path is one beam with the top layer. A ray
    /// out through a wedge's side face, its path running back through the wedge to a pin, curled only out to the face
    /// and was stiff without load. Never past where its ray leaves the top layer and the hull of the point's contour,
    /// though: a switch beyond both lies at the end of a walk under powder, which does not curl with the sheet.
    /// Whether a straight line A-E runs through material is not asked: the profile follows the path, and the line only
    /// gives the direction. Until 2026-11-24 a ray cast along A-E had to reach probe depth (ReachesAlong); on a slotted
    /// cone a slit 5mm below and 12mm out kept a slit corner's options off their E and on the shallow rim.
    /// </summary>
    private Cantilever OptionToCantilever(Cantilever option, Point64 origin, Func<double, double> convexHullExit)
    {
        if (double.IsNaN(option.CurvedPathAnchorX))
            return option;
        double ax = origin.X * StabilityAnalyser.MmPerClipperUnit, ay = origin.Y * StabilityAnalyser.MmPerClipperUnit;
        double dx = option.CurvedPathAnchorX - ax, dy = option.CurvedPathAnchorY - ay;
        double fromA = Math.Sqrt(dx * dx + dy * dy);
        if (fromA < _settings.CurvedPathFieldCellSizeMm)
            return option;
        (List<(double depth, double x, double y)> cells, int under)? walked = null;
        (List<(double depth, double x, double y)> cells, int under) Walked() =>
            walked ??= double.IsNaN(option.SwitchPointX) ? (new(), 0) : WalkCurvedPath(option);
        List<(double depth, double x, double y)> Under() => Walked().cells.GetRange(0, Walked().under);
        bool pinCase = IsPinCase(option, Under);
        double theta = Math.Atan2(dy, dx);
        if (pinCase || ComesBackToA(option, ax, ay, Walked().cells) || CurvedPathSwitch.TowardAnchor(option, ax, ay, theta) is not { } aimed)
        {
            if (pinCase && Under().Count > 0)
            {
                double end = option.WalkProfile is { Length: > 0 } profile ? profile[^1].Distance : option.EndDistance;
                double cap = Math.Min(end, Math.Max(option.SwitchPointDistance + FirstGap(Under()), option.LayerExitDistance));
                // past where its ray leaves the top layer and the hull of the point's contour, the sheet does not load
                // the lever; the ray's exit is on the grid and may lie a step past the exact hull
                if (Math.Max(convexHullExit(option.Angle), option.LayerExitDistance) is var limit && option.SwitchPointDistance > limit)
                    cap = Math.Min(cap, limit);
                option.CurlEndDistance = cap;
                option.CurlEndFromCurvedPathWalk = true;
            }
            option.CurvedPathProfile = CurvedPathWalkProfile(option, Walked().cells);
            // the top layer behind its anchor, along A-E: its own ray from A to S may be a fraction of a millimetre
            option.AnchorRegionLengthAlongAToE = Math.Max(0, _layerProbe.ExitAlong(origin, theta, _topLayer) - fromA);
            return option;
        }
        // where the top layer ends and the curl stops are not mapped: an option's oblique chord through a ring stays
        // in it far longer than A-E does
        aimed.LayerExitDistance = _layerProbe.ExitAlong(origin, theta, _topLayer);
        double pathEnd = aimed.WalkProfile is { Length: > 0 } walk ? walk[^1].Distance : aimed.EndDistance;
        aimed.CurlEndDistance = Math.Max(Math.Min(pathEnd, convexHullExit(theta)), aimed.LayerExitDistance);
        double ex = option.CurvedPathAnchorX, ey = option.CurvedPathAnchorY;
        aimed.CurvedPathProfile = CurvedPathWalkProfile(aimed, Walked().cells,
            c => fromA - Math.Sqrt((c.x - ex) * (c.x - ex) + (c.y - ey) * (c.y - ey)));
        return aimed;
    }

    /// <summary>
    /// How deep the material reaches below the top layer at a cell of a walked path, mm: the bottom of the column
    /// the path stands in - from the top layer down where the top layer has material there, otherwise the run of
    /// material the path is in, under powder - see LayerProbe.WallDepthAt - read across the path's field cell,
    /// which knows the path to its cell only, and never shallower than the path itself. Where the reads across the
    /// cell differ by no more than a 45 degree slope between them, or than a level step they are read on, the
    /// underside is tilted or curved and their average stands for the cell; where they differ more, a narrow fin
    /// or wall lies in the cell and its depth, the deepest, carries the path. The path's own depth is not enough:
    /// across a body and down are as short as down and across, and a path along a fin's flared top stayed in the
    /// top layer to the fin's root and dropped there.
    /// </summary>
    private double ColumnBottom((double depth, double x, double y) cell)
    {
        if (!_columnBottom.TryGetValue(cell, out double bottom))
            _columnBottom[cell] = bottom = ColumnBottomUncached(cell);
        return bottom;
    }

    private double ColumnBottomUncached((double depth, double x, double y) cell)
    {
        double half = 0.5 * _settings.CurvedPathFieldCellSizeMm;
        var reads = new List<(double x, double y, double depth)>(9);
        for (int a = -1; a <= 1; a++)
            for (int b = -1; b <= 1; b++)
            {
                double x = cell.x + a * half, y = cell.y + b * half;
                double top = _layerProbe.DepthAt(x, y);
                double read = top > 0 ? top : _layerProbe.WallDepthAt(x, y, cell.depth, ColumnBottomToleranceMm);
                if (read > 0)
                    reads.Add((x, y, read));
            }
        if (reads.Count == 0)
            return cell.depth;
        var deepest = reads.MaxBy(r => r.depth);
        var shallowest = reads.MinBy(r => r.depth);
        double spread = deepest.depth - shallowest.depth;
        double apart = Math.Sqrt(Math.Pow(deepest.x - shallowest.x, 2) + Math.Pow(deepest.y - shallowest.y, 2));
        double bottom = spread <= apart || spread <= LevelStepAt(deepest.depth) + 1e-9 ? reads.Average(r => r.depth) : deepest.depth;
        return Math.Max(cell.depth, bottom);
    }

    // The step of the graded levels up to a level's depth: from the next shallower level, mm.
    private double LevelStepAt(double depth)
    {
        double above = 0;
        for (int l = 0; _layerProbe.LevelDepth(l) > 0; l++)
            if (_layerProbe.LevelDepth(l) < depth - 1e-9)
                above = Math.Max(above, _layerProbe.LevelDepth(l));
        return depth - above;
    }

    // How far from a run of material a path's depth may lie and still be in it: a layer of the field either way.
    private const double ColumnBottomToleranceMm = 0.1;

    /// <summary>
    /// Whether an option's path ends under the top layer of the point's own part - see OwnPartCovers - with a gap
    /// between - a pin or a wall under an overhang, or a pin leaning away under it - so that it is not aimed at its
    /// curved path anchor E. With E in the top layer, where the material under it does not reach the probe depth
    /// anywhere in E's cell or the cells around it - E is only known to its cell, and the field's cells take in what
    /// only touches them - read off the depth map at its own resolution: the path to it curves round. With E outside
    /// the top layer, where its path has the gap near its end under the top layer - see WalkCurvedPath,
    /// CellLookedAtForGap and GapAround: not a shell carrying it on down. A window of one layer has nothing under its
    /// top to tell them apart: no gap.
    /// </summary>
    private bool IsPinCase(Cantilever option, Func<List<(double depth, double x, double y)>> path)
    {
        if (_fields.Count < 2)
            return false;
        var top = _fields[^1];
        double ex = option.CurvedPathAnchorX, ey = option.CurvedPathAnchorY;
        if (!float.IsPositiveInfinity(top.CurvedPathAnchorDistanceAt(ex, ey)) && OwnPartCovers(ex, ey))
        {
            double cell = _settings.CurvedPathFieldCellSizeMm;
            var key = top.CellAt(ex, ey);
            if (!_depthAround.TryGetValue(key, out double deepest))
            {
                // E's cell and the cells around it, three cells across, at the depth map's resolution
                double across = 3 * cell;
                int n = Math.Max(1, (int)Math.Ceiling(across / _settings.DepthMapCellSizeMm));
                deepest = 0;
                for (int i = 0; i < n; i++)
                    for (int j = 0; j < n; j++)
                        deepest = Math.Max(deepest, _layerProbe.DepthAt(ex + ((i + 0.5) / n - 0.5) * across, ey + ((j + 0.5) / n - 0.5) * across));
                _depthAround[key] = deepest;
            }
            return deepest < _layerProbe.ProbeDepth - CantileverGeometry.SliceContactToleranceMm;
        }
        var way = path();
        if (way.Count == 0)
            return false;
        var (withDepth, horizontal) = PathLengths(way);
        int k = CellLookedAtForGap(withDepth, horizontal);
        return way[k].depth > 0 && GapAround(way[k].depth, way[k].x, way[k].y);
    }

    // Whether the point's own part in the top layer covers some of the field cell centred at (x, y), mm. Another
    // part's section there is no overhang over the path: on a ladder of 0.3mm blades at 10 degrees joined by pins, the
    // bottom blade's paths down its own side edge had their first cell under the next blade's section, read as a pin
    // under an overhang, and its point read 0.146 where the same blade alone, a finger, reads 0.042.
    private bool OwnPartCovers(double x, double y)
    {
        if (!_ownPartCovers.TryGetValue((x, y), out bool covers))
            _ownPartCovers[(x, y)] = covers = OwnPartCoversUncached(x, y);
        return covers;
    }

    private bool OwnPartCoversUncached(double x, double y)
    {
        double half = 0.5 * _settings.CurvedPathFieldCellSizeMm;
        var cell = new Path64
        {
            new Point64((x - half) / StabilityAnalyser.MmPerClipperUnit, (y - half) / StabilityAnalyser.MmPerClipperUnit), new Point64((x + half) / StabilityAnalyser.MmPerClipperUnit, (y - half) / StabilityAnalyser.MmPerClipperUnit),
            new Point64((x + half) / StabilityAnalyser.MmPerClipperUnit, (y + half) / StabilityAnalyser.MmPerClipperUnit), new Point64((x - half) / StabilityAnalyser.MmPerClipperUnit, (y + half) / StabilityAnalyser.MmPerClipperUnit)
        };
        return Clipper.Area(Clipper.Intersect(new Paths64 { cell }, _topLayer.ContourAndHoles, FillRule.NonZero)) > 0;
    }

    // Whether an option's path comes back toward the analysis point A: somewhere closer to A than ComesBackShare of
    // its switch point S's distance less a cell of the field, which knows the path to its cells' centres only.
    // OptionToCantilever at E, the way from A to S would come to nothing: on a wedge, a ray to the top of a pin that
    // leans back past A toward its foot became a lever of a few mm reaching probe depth.
    private bool ComesBackToA(Cantilever option, double ax, double ay, List<(double depth, double x, double y)> path)
    {
        if (double.IsNaN(option.SwitchPointX))
            return false;
        double closer = ComesBackShare * (Math.Sqrt(Math.Pow(option.SwitchPointX - ax, 2) + Math.Pow(option.SwitchPointY - ay, 2)) - _settings.CurvedPathFieldCellSizeMm);
        foreach (var (_, x, y) in path)
            if (Math.Sqrt((x - ax) * (x - ax) + (y - ay) * (y - ay)) < closer)
                return true;
        return false;
    }

    // How close to A, as a share of its switch point's distance less a cell, an option's path may come and still be
    // aimed at its curved path anchor.
    private const double ComesBackShare = 0.9;

    // How far short of the path a column may stop and still count as reaching it: under two layers.
    private const double ColumnReachToleranceMm = 0.05;

    // Where along its way under the top layer a path is looked at for a gap at its end: short of the last cell, which
    // only just lies under the layer's edge - a little of a gap there is no matter.
    private const double GapCheckShareOfWay = 0.95;

    // The cell of a path its end is looked at: GapCheckShareOfWay along it, sideways and down, but at least a cell
    // sideways before its last, which the field takes in where the top layer only touches it - where it runs that far.
    private int CellLookedAtForGap(double[] withDepth, double[] horizontal)
    {
        int k = Array.FindIndex(withDepth, l => l >= GapCheckShareOfWay * withDepth[^1] - 1e-9);
        if (horizontal[^1] >= _settings.CurvedPathFieldCellSizeMm)
            while (k > 0 && horizontal[^1] - horizontal[k] < _settings.CurvedPathFieldCellSizeMm)
                k--;
        return k;
    }

    /// <summary>
    /// An option's path, followed from its switch point S down toward its anchor across the saved layers' fields, in
    /// each to where it drops to the next - see CurvedPathAnchorDistanceField.SavedField.CurvedPathWalk - from the
    /// field the path starts in down to probe depth: per cell, its depth below the top layer and its centre, mm; and
    /// how many of its cells come before it leaves the top layer's contour - the first below the top layer where the
    /// top layer has no cell.
    /// </summary>
    private (List<(double depth, double x, double y)> cells, int under) WalkCurvedPath(Cantilever option)
    {
        var top = _fields[^1];
        int i = _fields.Count - 1;
        if (option.CurvedPathStartField != null)
            for (int j = 0; j < _fields.Count; j++)
                if (ReferenceEquals(_fields[j], option.CurvedPathStartField))
                    i = j;
        double probe = _layerProbe.ProbeDepth;
        double x = option.SwitchPointX, y = option.SwitchPointY;
        var path = new List<(double depth, double x, double y)>();
        int under = -1;
        for (; i >= 0; i--)
        {
            var field = _fields[i];
            double depth = top.Height - field.Height;
            if (depth > probe + CantileverGeometry.SliceContactToleranceMm)
                break;
            var way = field.CurvedPathWalk(x, y, i > 0 ? _fields[i - 1] : null);
            if (way.Count == 0)
                break;
            foreach (var (px, py) in way)
            {
                if (under < 0 && depth > 0 && !(top.HasCell(px, py) && OwnPartCovers(px, py)))
                    under = path.Count;
                path.Add((depth, px, py));
            }
            (x, y) = way[^1];
        }
        return (path, under < 0 ? path.Count : under);
    }

    /// <summary>
    /// A switch option's depth profile past its switch point S along its path as walked, for the re-read from S in
    /// place of the straight line to its anchor - see CurvedPathSwitch.ReReadFromSwitchPoint: per cell where
    /// along the lever and how deep the material reaches there - see ColumnBottom - but no shallower than the
    /// cantilever at S; down to probe depth at the path's end. The route follows the material: a straight S-E ran
    /// beside a narrow fin the path goes down, or across powder, and a curved wall bends away from it. A path out of a
    /// wedge's side face back through the wedge to a pin runs as shallow as the wedge to the pin's top, where the
    /// straight line to the pin's foot crossed only powder, bridged straight down. Null where there is no path.
    /// </summary>
    /// <param name="at">Where along the lever a cell of the path lies, kept from going back and within S and the path's
    /// end; null: its length sideways from S, stretched onto the path's own length on the lever.</param>
    private (double Distance, double Depth)[]? CurvedPathWalkProfile(Cantilever option, List<(double depth, double x, double y)> path,
        Func<(double depth, double x, double y), double>? at = null)
    {
        if (path.Count == 0 || option.WalkProfile is not { Length: > 0 } profile || double.IsNaN(option.SwitchPointDistance))
            return null;
        var (_, horizontal) = PathLengths(path);
        double s = option.SwitchPointDistance, end = profile[^1].Distance, probe = _layerProbe.ProbeDepth;
        double stretch = horizontal[^1] > 0 ? (end - s) / horizontal[^1] : 0;
        double atS = double.IsNaN(option.SwitchPointDepth) ? 0 : option.SwitchPointDepth;
        var nodes = new List<(double Distance, double Depth)>();
        double reached = s;
        foreach (var (k, cell) in path.Select((c, k) => (k, c)))
        {
            double distance = at == null ? s + horizontal[k] * stretch : reached = Math.Max(reached, Math.Clamp(at(cell), s, end));
            var node = (distance, Math.Min(probe, Math.Max(atS, ColumnBottom(cell))));
            // a run straight down or straight along needs its ends only
            if (nodes.Count >= 2 && (node.Item1 == nodes[^1].Distance && node.Item1 == nodes[^2].Distance
                                     || node.Item2 == nodes[^1].Depth && node.Item2 == nodes[^2].Depth))
                nodes[^1] = node;
            else
                nodes.Add(node);
        }
        if (nodes[^1].Depth < probe)
            nodes.Add((end, probe));
        return nodes.ToArray();
    }

    // A path's length so far at each of its cells, sideways and down, and sideways alone.
    private static (double[] withDepth, double[] horizontal) PathLengths(List<(double depth, double x, double y)> path)
    {
        var withDepth = new double[path.Count];
        var horizontal = new double[path.Count];
        for (int k = 1; k < path.Count; k++)
        {
            double dx = path[k].x - path[k - 1].x, dy = path[k].y - path[k - 1].y, dz = path[k].depth - path[k - 1].depth;
            withDepth[k] = withDepth[k - 1] + Math.Sqrt(dx * dx + dy * dy + dz * dz);
            horizontal[k] = horizontal[k - 1] + Math.Sqrt(dx * dx + dy * dy);
        }
        return (withDepth, horizontal);
    }

    /// <summary>
    /// Where a path with a gap between the top layer and its end first has one, how far from its start, sideways only,
    /// mm: by halving the stretch from the start, without a gap, to where its end was looked at - GapCheckShareOfWay
    /// along it, sideways and down - its middle first, then the middle of the half toward the start where that has a
    /// gap, else of the half toward the end - StabilityAnalysisSettings.GapCheckBisections times - see GapAround. A
    /// connection with gaps only between the points looked at counts as solid.
    /// </summary>
    private double FirstGap(List<(double depth, double x, double y)> path)
    {
        var (withDepth, horizontal) = PathLengths(path);
        int first = CellLookedAtForGap(withDepth, horizontal);
        double clear = 0, gapAt = withDepth[first];
        for (int b = 0; b < _settings.GapCheckBisections; b++)
        {
            double middle = 0.5 * (clear + gapAt);
            int k = Array.FindIndex(withDepth, l => l >= middle - 1e-9);
            if (path[k].depth > 0 && GapAround(path[k].depth, path[k].x, path[k].y))
                (gapAt, first) = (middle, k);
            else
                clear = middle;
        }
        return horizontal[first];
    }

    // Whether the path at a cell of the layer a depth below the top one, centred at (px, py), has a gap above it: in
    // the cell or the cells around it - the field knows the path to its cell only, and a pin's section reaches into
    // the next one; on a wedge, where it stands at the free edge, its half under the edge - see
    // LayerProbe.GapUnderTop.
    private bool GapAround(double depth, double px, double py)
    {
        int layer = _layerProbe.LayerAtDepth(depth);
        double cell = _settings.CurvedPathFieldCellSizeMm;
        for (int a = -1; a <= 1; a++)
            for (int b = -1; b <= 1; b++)
                if (_layerProbe.GapUnderTop(layer, px + a * cell, py + b * cell, cell, _settings.DepthMapCellSizeMm, ColumnReachToleranceMm))
                    return true;
        return false;
    }
}
