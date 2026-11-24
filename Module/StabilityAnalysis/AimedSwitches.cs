using Clipper2ZLib;
using StabilityAnalysis;

public partial class ParallelStabilityAnalyser
{
    /// <summary>
    /// Sets on a switched ray its switch distance - at, along the ray from origin - and its path anchor E: where its
    /// anchor path reaches the window's bottom, carried in the field. A switch within a cell of the window's bottom is
    /// its own anchor. Nothing where the field has no path from the switch.
    /// </summary>
    private static void AimAtPathAnchor(Ray switched, Point64 origin, double orientation, double at,
        AnchorPathField.LayerDistances field, double cellMm)
    {
        double sx = (origin.X + Math.Cos(orientation) * at / Accuracy) * Accuracy;
        double sy = (origin.Y + Math.Sin(orientation) * at / Accuracy) * Accuracy;
        double distance = field.DistanceNear(sx, sy);
        if (double.IsPositiveInfinity(distance))
            return;
        switched.SwitchAt = at;
        (switched.SwitchX, switched.SwitchY) = (sx, sy);
        switched.PathField = field;
        if (distance < cellMm)
            (switched.PathAnchorX, switched.PathAnchorY) = (sx, sy);
        else if (field.AnchorNear(sx, sy) is { } anchor)
            (switched.PathAnchorX, switched.PathAnchorY) = anchor;
    }

    /// <summary>
    /// A point's switch options aimed at their path anchors, one layer's worth: what decides, per option, whether its
    /// cantilever turns from its ray to point from the analysis point A at its anchor E, and what it then looks like.
    /// </summary>
    private sealed class SwitchAiming
    {
        private readonly GridRayCaster _grid;
        private readonly IReadOnlyList<AnchorPathField.LayerDistances> _fields;
        private readonly LayerRegion _topLayer;
        private readonly StabilityAnalysisSettings _settings;

        // The deepest the material around a path anchor's cell reaches, by that cell, for the layer.
        private readonly Dictionary<(int, int), double> _depthAround = new();

        // OwnPartCovers by cell centre, for this instance's region: its points' paths run through the same cells, and each
        // test clips against the whole top layer - on a solid cone every path stays under it down to probe depth, which
        // took the analysis from 11s to 52s.
        private readonly Dictionary<(double, double), bool> _ownPartCovers = new();

        public SwitchAiming(GridRayCaster grid, IReadOnlyList<AnchorPathField.LayerDistances> fields, LayerRegion topLayer,
            StabilityAnalysisSettings settings)
        {
            _grid = grid;
            _fields = fields;
            _topLayer = topLayer;
            _settings = settings;
        }

        /// <summary>
        /// The point's switch groups with their options aimed - see Aimed - and of options whose cantilevers take
        /// the same direction, within half the fan's step, only one: the same support seen from two rays, which would
        /// otherwise count twice. Of two such options of different rays, the one that alone leaves the lower
        /// deflection stays, of two alike the one turned least from its own ray - each weighed re-read from its switch,
        /// as it will stand: on their ramps to probe depth at E they are nearly alike, while S-E reads what lies under
        /// the line from their own switch on. On the DAP demo print the options of a point at the end of a flared fin,
        /// 2mm beside the fin's own wall, all aimed at one E down the fin, had ramps of 0.039-0.049; the one kept, its
        /// switch beside the fin, read 0.95 along the flare, where those whose switch lay on the fin read 0.04. An option within half a step of a
        /// direct ray other than its own goes where that ray alone leaves no higher deflection, the direction having
        /// its cantilever already; where the option is the better one, both stay. The option is judged there as it will
        /// stand, re-read from its switch: on its ramp to probe depth at E it came out stiffer than the ray beside it,
        /// re-read softer, and on the 2mm wide knee two such options beside the ray straight back took the point 7%
        /// above the ray alone. A direct ray running along a thin
        /// wall's flared top, over skin alone, otherwise stood for its direction while the switches beside it went down
        /// the wall: on the DAP demo print a point on such a fin read 13.2 instead of 0.047. Leaving the ray out instead
        /// took the solid and hollow cones' low points 2-5 points further from the FE. A ray short of probe depth with an
        /// option left is completed on one of them, never left out.
        /// </summary>
        /// <param name="rays">The point's rays, in the order their groups are aimed.</param>
        /// <param name="contribution">A cantilever's share of the point's system - see SwitchesByDeflection.</param>
        /// <param name="reread">Re-reads an option from its switch - see ParallelStabilityAnalyser.ReadCompletionFromSwitch.</param>
        /// <param name="castAt">A ray from the point at an angle, cast and walked down tilted walls as the point's own are.</param>
        public List<SwitchGroup> Aim(List<SwitchGroup> groups, Dictionary<Ray, int> groupOf, IReadOnlyList<Ray> rays,
            PointRays point, Func<double, double> contourBound, Func<FactorizedRay, (double[] stiffness, double[] load)> contribution,
            Action<Ray> reread, Func<double, Ray> castAt)
        {
            var aimed = new Dictionary<int, List<Ray>>();
            var own = new Dictionary<int, double>();
            foreach (var ray in rays)
                if (groupOf.TryGetValue(ray, out int g) && !aimed.ContainsKey(g))
                {
                    aimed[g] = groups[g].Options.Select(o => Aimed(o, point.AnalysisPoint, contourBound, castAt)).ToList();
                    own[g] = ray.Orientation;
                }

            double halfStep = Math.PI / _settings.RayCount;
            double Off(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, 2 * Math.PI));
            double Alone(Ray r)
            {
                var (k, f) = contribution(new FactorizedRay(r, 1));
                return RayCantileverAnalyser.Solve3x3Symmetric(k, f);
            }
            var all = aimed.SelectMany(kv => kv.Value.Select(r => (g: kv.Key, r))).ToList();
            // options of different rays in the same direction are weighed as they will stand, re-read from their switch
            foreach (var (g1, r1) in all)
                if (all.Any(o => o.g != g1 && Off(r1.Orientation, o.r.Orientation) < halfStep))
                    reread(r1);
            var alone = all.ToDictionary(a => a.r, a => Alone(a.r), ReferenceEqualityComparer.Instance);
            var drop = new HashSet<Ray>(ReferenceEqualityComparer.Instance);
            foreach (var (g1, r1) in all)
                foreach (var (g2, r2) in all)
                {
                    if (g2 == g1 || Off(r1.Orientation, r2.Orientation) >= halfStep)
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
                    double turned1 = Off(own[g1], r1.Orientation), turned2 = Off(own[g2], r2.Orientation);
                    if (turned2 < turned1 || (turned2 == turned1 && g2 < g1))
                    {
                        drop.Add(r1);
                        break;
                    }
                }
            var aloneDirect = new Dictionary<Ray, double>(ReferenceEqualityComparer.Instance);
            double AloneDirect(Ray d) => aloneDirect.TryGetValue(d, out double w) ? w : aloneDirect[d] = Alone(d);
            foreach (var (g1, r1) in all)
            {
                var beside = point.Rays.Where(d => !ReferenceEquals(d, groups[g1].Default)
                                                   && Off(r1.Orientation, d.Orientation) < halfStep).ToList();
                if (beside.Count == 0)
                    continue;
                reread(r1);
                double alone1 = Alone(r1);
                if (beside.Any(d => !(alone1 < AloneDirect(d))))
                    drop.Add(r1);
            }

            return groups.Select((group, g) => new SwitchGroup(group.Default,
                aimed[g].Where(r => !drop.Contains(r)).ToList(), group.Default == null)).ToList();
        }

        /// <summary>
        /// A switch option as its cantilever: aimed from A at its path anchor E where its path runs on down a shell -
        /// without a gap at its end, see GapAtEnd - its profile mapped onto A-E by how far each point has come toward E -
        /// see TowardAnchor - and its exit and curl cap taken along A-E; otherwise as it is, along its own ray to the
        /// switch and on along its path - a pin, or a body the path curves round. One with E within a cell of A also stays
        /// as it is, and so does one whose path comes back toward A - see ComesBackToA. One left as it is whose path ends
        /// under the top layer with a gap - see GapAtEnd - curls along the
        /// path out to where that gap begins - see FirstGap: up to there the path is one beam with the top layer. A ray
        /// out through a wedge's side face, its path running back through the wedge to a pin, curled only out to the face
        /// and was stiff without load. Never past where its ray leaves the top layer and the hull of the point's contour,
        /// though: a switch beyond both lies at the end of a walk under powder, which does not curl with the sheet. One whose straight line A-E a direct ray could not take down to probe depth also
        /// stays as it is - see ReachesAlong.
        /// </summary>
        private Ray Aimed(Ray option, Point64 origin, Func<double, double> contourBound, Func<double, Ray> castAt)
        {
            if (double.IsNaN(option.PathAnchorX))
                return option;
            double ax = origin.X * Accuracy, ay = origin.Y * Accuracy;
            double dx = option.PathAnchorX - ax, dy = option.PathAnchorY - ay;
            double fromA = Math.Sqrt(dx * dx + dy * dy);
            if (fromA < _settings.AnchorPathCellMm)
                return option;
            (List<(double depth, double x, double y)> cells, int under)? walked = null;
            (List<(double depth, double x, double y)> cells, int under) Walked() =>
                walked ??= double.IsNaN(option.SwitchX) ? (new(), 0) : PathFrom(option);
            List<(double depth, double x, double y)> Under() => Walked().cells.GetRange(0, Walked().under);
            bool gapAtEnd = GapAtEnd(option, Under);
            double theta = Math.Atan2(dy, dx);
            if (gapAtEnd || ComesBackToA(option, ax, ay, Walked().cells) || !ReachesAlong(castAt, theta, fromA)
                || TowardAnchor(option, ax, ay, theta) is not { } aimed)
            {
                if (gapAtEnd && Under().Count > 0)
                {
                    double end = option.WalkProfile is { Length: > 0 } profile ? profile[^1].Distance : option.EndDistance;
                    double cap = Math.Min(end, Math.Max(option.SwitchAt + FirstGap(Under()), option.ExitDistance));
                    // past where its ray leaves the top layer and the hull of the point's contour, the sheet does not load
                    // the lever; the ray's exit is on the grid and may lie a step past the exact hull
                    if (Math.Max(contourBound(option.Orientation), option.ExitDistance) is var limit && option.SwitchAt > limit)
                        cap = Math.Min(cap, limit);
                    option.CapDistance = cap;
                    option.CapAlongPath = true;
                }
                option.PathProfile = WalkedProfile(option, Walked().cells);
                // the top layer behind its anchor, along A-E: its own ray from A to S may be a fraction of a millimetre
                option.AnchorSpan = Math.Max(0, _grid.ExitAlong(origin, theta, _topLayer) - fromA);
                return option;
            }
            // where the top layer ends and the curl stops are not mapped: an option's oblique chord through a ring stays
            // in it far longer than A-E does
            aimed.ExitDistance = _grid.ExitAlong(origin, theta, _topLayer);
            double pathEnd = aimed.WalkProfile is { Length: > 0 } walk ? walk[^1].Distance : aimed.EndDistance;
            aimed.CapDistance = Math.Max(Math.Min(pathEnd, contourBound(theta)), aimed.ExitDistance);
            double ex = option.PathAnchorX, ey = option.PathAnchorY;
            aimed.PathProfile = WalkedProfile(aimed, Walked().cells,
                c => fromA - Math.Sqrt((c.x - ex) * (c.x - ex) + (c.y - ey) * (c.y - ey)));
            return aimed;
        }

        /// <summary>
        /// How deep the material reaches below the top layer at a cell of a walked path, mm: the bottom of the column
        /// the path stands in - from the top layer down where the top layer has material there, otherwise the run of
        /// material the path is in, under powder - see GridRayCaster.WallDepthAt - read across the path's field cell,
        /// which knows the path to its cell only, and never shallower than the path itself. Where the reads across the
        /// cell differ by no more than a 45 degree slope between them, or than a step of the ladder they are read on, the
        /// underside is tilted or curved and their average stands for the cell; where they differ more, a narrow fin
        /// or wall lies in the cell and its depth, the deepest, carries the path. The path's own depth is not enough:
        /// across a body and down are as short as down and across, and a path along a fin's flared top stayed in the
        /// top layer to the fin's root and dropped there.
        /// </summary>
        private double ColumnBottom((double depth, double x, double y) cell)
        {
            double half = 0.5 * _settings.AnchorPathCellMm;
            var reads = new List<(double x, double y, double depth)>(9);
            for (int a = -1; a <= 1; a++)
                for (int b = -1; b <= 1; b++)
                {
                    double x = cell.x + a * half, y = cell.y + b * half;
                    double top = _grid.DepthAt(x, y);
                    double read = top > 0 ? top : _grid.WallDepthAt(x, y, cell.depth, ColumnBottomToleranceMm);
                    if (read > 0)
                        reads.Add((x, y, read));
                }
            if (reads.Count == 0)
                return cell.depth;
            var deepest = reads.MaxBy(r => r.depth);
            var shallowest = reads.MinBy(r => r.depth);
            double spread = deepest.depth - shallowest.depth;
            double apart = Math.Sqrt(Math.Pow(deepest.x - shallowest.x, 2) + Math.Pow(deepest.y - shallowest.y, 2));
            double bottom = spread <= apart || spread <= LadderStepAt(deepest.depth) + 1e-9 ? reads.Average(r => r.depth) : deepest.depth;
            return Math.Max(cell.depth, bottom);
        }

        // The step of the ladder up to a level's depth: from the next shallower level, mm.
        private double LadderStepAt(double depth)
        {
            double above = 0;
            for (int l = 0; _grid.LevelDepth(l) > 0; l++)
                if (_grid.LevelDepth(l) < depth - 1e-9)
                    above = Math.Max(above, _grid.LevelDepth(l));
            return depth - above;
        }

        // How far from a run of material a path's depth may lie and still be in it: a layer of the field either way.
        private const double ColumnBottomToleranceMm = 0.1;

        /// <summary>
        /// Whether an option's path ends under the top layer of the point's own part - see OwnPartCovers - with a gap between - a pin or a wall under an overhang, or a
        /// pin leaning away under it - so that it is not aimed at its path anchor E. With E in the top layer, where the
        /// material under it does not reach the probe depth anywhere in E's cell or the cells around it - E is only known
        /// to its cell, and the field's cells take in what only touches them - read off the depth map at its own
        /// resolution: the path to it curves round. With E outside the top layer, where its path has the gap near its end
        /// under the top layer - see PathFrom, EndLooked and GapAround: not a shell carrying it on down. A window of one
        /// layer has nothing under its top to tell them apart: no gap.
        /// </summary>
        private bool GapAtEnd(Ray option, Func<List<(double depth, double x, double y)>> path)
        {
            if (_fields.Count < 2)
                return false;
            var top = _fields[^1];
            double ex = option.PathAnchorX, ey = option.PathAnchorY;
            if (!float.IsPositiveInfinity(top.DistanceAt(ex, ey)) && OwnPartCovers(ex, ey))
            {
                double cell = _settings.AnchorPathCellMm;
                var key = top.CellAt(ex, ey);
                if (!_depthAround.TryGetValue(key, out double deepest))
                {
                    // E's cell and the cells around it, three cells across, at the depth map's resolution
                    double across = 3 * cell;
                    int n = Math.Max(1, (int)Math.Ceiling(across / _settings.DepthGridCellMm));
                    deepest = 0;
                    for (int i = 0; i < n; i++)
                        for (int j = 0; j < n; j++)
                            deepest = Math.Max(deepest, _grid.DepthAt(ex + ((i + 0.5) / n - 0.5) * across, ey + ((j + 0.5) / n - 0.5) * across));
                    _depthAround[key] = deepest;
                }
                return deepest < _grid.DeepestLevelDepth - RayGeometry.SliceContactToleranceMm;
            }
            var way = path();
            if (way.Count == 0)
                return false;
            var (along, sideways) = Lengths(way);
            int k = EndLooked(along, sideways);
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
            double half = 0.5 * _settings.AnchorPathCellMm;
            var cell = new Path64
            {
                new Point64((x - half) / Accuracy, (y - half) / Accuracy), new Point64((x + half) / Accuracy, (y - half) / Accuracy),
                new Point64((x + half) / Accuracy, (y + half) / Accuracy), new Point64((x - half) / Accuracy, (y + half) / Accuracy)
            };
            return Clipper.Area(Clipper.Intersect(new Paths64 { cell }, _topLayer.ContourAndHoles, FillRule.NonZero)) > 0;
        }

        // Whether an option's path comes back toward the analysis point A: somewhere closer to A than ComesBackShare of
        // its switch point S's distance less a cell of the field, which knows the path to its cells' centres only. Aimed
        // at E, the way from A to S would come to nothing: on a wedge, a ray to the top of a pin that leans back past A
        // toward its foot became a lever of a few mm reaching probe depth.
        private bool ComesBackToA(Ray option, double ax, double ay, List<(double depth, double x, double y)> path)
        {
            if (double.IsNaN(option.SwitchX))
                return false;
            double closer = ComesBackShare * (Math.Sqrt(Math.Pow(option.SwitchX - ax, 2) + Math.Pow(option.SwitchY - ay, 2)) - _settings.AnchorPathCellMm);
            foreach (var (_, x, y) in path)
                if (Math.Sqrt((x - ax) * (x - ax) + (y - ay) * (y - ay)) < closer)
                    return true;
            return false;
        }

        /// <summary>
        /// Whether a direct ray from A toward the path anchor E, cast and walked down tilted walls - through material
        /// joined to the stretch it stands on only - reaches probe depth: the aimed cantilever is read along A-E, and
        /// only material connected along that line carries it. E is known to its field's cell only: a ray half a cell
        /// to either side of it counts as well. On GMPPU a tooth hanging off a body's side was aimed straight across
        /// 10mm of powder at an anchor in the body, the re-read held the tooth's 1.5mm depth over the gap and the point
        /// read 0.33 instead of 0.03; at a half dome's cut end the ray along the cut face left it through the face
        /// by half a degree on one side and not on the other, without the cell to either side. The point's own fan ray
        /// nearest E's direction, up to 4.5 degrees off, would not do: on the 2D sections it left the narrow parts
        /// the line A-E stays in, and the knees came out 20% stiffer.
        /// </summary>
        private bool ReachesAlong(Func<double, Ray> castAt, double theta, double fromA)
        {
            double probe = _grid.DeepestLevelDepth - RayGeometry.SliceContactToleranceMm;
            double halfCell = Math.Atan2(0.5 * _settings.AnchorPathCellMm, fromA);
            return castAt(theta).ReachedDepth >= probe || castAt(theta - halfCell).ReachedDepth >= probe
                                                       || castAt(theta + halfCell).ReachedDepth >= probe;
        }

        // How close to A, as a share of its switch point's distance less a cell, an option's path may come and still be
        // aimed at its path anchor.
        private const double ComesBackShare = 0.9;

        // How far short of the path a column may stop and still count as reaching it: under two layers.
        private const double ColumnReachToleranceMm = 0.05;

        // Where along its way under the top layer a path is looked at for a gap at its end: short of the last cell, which
        // only just lies under the layer's edge - a little of a gap there is no matter.
        private const double GapCheckShareOfWay = 0.95;

        // The cell of a path its end is looked at: GapCheckShareOfWay along it, sideways and down, but at least a cell
        // sideways before its last, which the field takes in where the top layer only touches it - where it runs that far.
        private int EndLooked(double[] along, double[] sideways)
        {
            int k = Array.FindIndex(along, l => l >= GapCheckShareOfWay * along[^1] - 1e-9);
            if (sideways[^1] >= _settings.AnchorPathCellMm)
                while (k > 0 && sideways[^1] - sideways[k] < _settings.AnchorPathCellMm)
                    k--;
            return k;
        }

        /// <summary>
        /// An option's path, followed from its switch point S down toward its anchor across the saved layers' fields, in
        /// each to where it drops to the next - see AnchorPathField.LayerDistances.WayAcross - from the field the path
        /// starts in down to probe depth: per cell, its depth below the top layer and its centre, mm; and how many of its
        /// cells come before it leaves the top layer's contour - the first below the top layer where the top layer has
        /// no cell.
        /// </summary>
        private (List<(double depth, double x, double y)> cells, int under) PathFrom(Ray option)
        {
            var top = _fields[^1];
            int i = _fields.Count - 1;
            if (option.PathField != null)
                for (int j = 0; j < _fields.Count; j++)
                    if (ReferenceEquals(_fields[j], option.PathField))
                        i = j;
            double probe = _grid.DeepestLevelDepth;
            double x = option.SwitchX, y = option.SwitchY;
            var path = new List<(double depth, double x, double y)>();
            int under = -1;
            for (; i >= 0; i--)
            {
                var field = _fields[i];
                double depth = top.Height - field.Height;
                if (depth > probe + RayGeometry.SliceContactToleranceMm)
                    break;
                var way = field.WayAcross(x, y, i > 0 ? _fields[i - 1] : null);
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
        /// A completion's depth profile past its switch point S along its path as walked, for the re-read from S in place
        /// of the straight line to its anchor - see ParallelStabilityAnalyser.ReadCompletionFromSwitch: per cell where
        /// along the lever and how deep the material reaches there - see ColumnBottom - but no shallower than the
        /// cantilever at S; down to probe depth at the path's end. The route follows the material: a straight S-E ran
        /// beside a narrow fin the path goes down, or across powder, and a curved wall bends away from it. A path out of a
        /// wedge's side face back through the wedge to a pin runs as shallow as the wedge to the pin's top, where the
        /// straight line to the pin's foot crossed only powder, bridged straight down. Null where there is no path.
        /// </summary>
        /// <param name="at">Where along the lever a cell of the path lies, kept from going back and within S and the path's
        /// end; null: its length sideways from S, stretched onto the path's own length on the lever.</param>
        private (double Distance, double Depth)[]? WalkedProfile(Ray option, List<(double depth, double x, double y)> path,
            Func<(double depth, double x, double y), double>? at = null)
        {
            if (path.Count == 0 || option.WalkProfile is not { Length: > 0 } profile || double.IsNaN(option.SwitchAt))
                return null;
            var (_, sideways) = Lengths(path);
            double s = option.SwitchAt, end = profile[^1].Distance, probe = _grid.DeepestLevelDepth;
            double stretch = sideways[^1] > 0 ? (end - s) / sideways[^1] : 0;
            double atS = double.IsNaN(option.SwitchDepth) ? 0 : option.SwitchDepth;
            var nodes = new List<(double Distance, double Depth)>();
            double reached = s;
            foreach (var (k, cell) in path.Select((c, k) => (k, c)))
            {
                double distance = at == null ? s + sideways[k] * stretch : reached = Math.Max(reached, Math.Clamp(at(cell), s, end));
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
        private static (double[] along, double[] sideways) Lengths(List<(double depth, double x, double y)> path)
        {
            var along = new double[path.Count];
            var sideways = new double[path.Count];
            for (int k = 1; k < path.Count; k++)
            {
                double dx = path[k].x - path[k - 1].x, dy = path[k].y - path[k - 1].y, dz = path[k].depth - path[k - 1].depth;
                along[k] = along[k - 1] + Math.Sqrt(dx * dx + dy * dy + dz * dz);
                sideways[k] = sideways[k - 1] + Math.Sqrt(dx * dx + dy * dy);
            }
            return (along, sideways);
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
            var (along, sideways) = Lengths(path);
            int first = EndLooked(along, sideways);
            double clear = 0, gapAt = along[first];
            for (int b = 0; b < _settings.GapCheckBisections; b++)
            {
                double middle = 0.5 * (clear + gapAt);
                int k = Array.FindIndex(along, l => l >= middle - 1e-9);
                if (path[k].depth > 0 && GapAround(path[k].depth, path[k].x, path[k].y))
                    (gapAt, first) = (middle, k);
                else
                    clear = middle;
            }
            return sideways[first];
        }

        // Whether the path at a cell of the layer a depth below the top one, centred at (px, py), has a gap above it: in
        // the cell or the cells around it - the field knows the path to its cell only, and a pin's section reaches into
        // the next one; on a wedge, where it stands at the free edge, its half under the edge - see
        // GridRayCaster.GapUnderTop.
        private bool GapAround(double depth, double px, double py)
        {
            int layer = _grid.LayerAtDepth(depth);
            double cell = _settings.AnchorPathCellMm;
            for (int a = -1; a <= 1; a++)
                for (int b = -1; b <= 1; b++)
                    if (_grid.GapUnderTop(layer, px + a * cell, py + b * cell, cell, _settings.DepthGridCellMm, ColumnReachToleranceMm))
                        return true;
            return false;
        }
    }

    /// <summary>
    /// A switch option's profile laid onto the line from A at angle theta to its path anchor E: every point of it
    /// placed by how far it has come toward E, |A-E| - |P-E|. On a cone with its anchor near the axis that is the
    /// distance from the rim, and a path heading for E keeps its length. Along the ray to the switch S by the point's
    /// own distance to E, never back once the ray passes E; the path after S, whose points are not known, evenly over
    /// what is left, its depth ramping from S's to the probe depth at E. Null where the path ends at S.
    /// </summary>
    private static Ray? TowardAnchor(Ray option, double ax, double ay, double theta)
    {
        double ex = option.PathAnchorX - ax, ey = option.PathAnchorY - ay, total = Math.Sqrt(ex * ex + ey * ey);
        double pathEnd = option.WalkProfile is { Length: > 0 } walk ? walk[^1].Distance : option.EndDistance;
        double s = option.SwitchAt;
        if (pathEnd <= s)
            return null;
        double ux = Math.Cos(option.Orientation), uy = Math.Sin(option.Orientation);
        double along = ex * ux + ey * uy, across = Math.Abs(ex * uy - ey * ux);
        double Progress(double x)
        {
            double a = Math.Min(x, Math.Max(along, 0));
            return total - Math.Sqrt((along - a) * (along - a) + across * across);
        }
        double atSwitch = Progress(s);
        var aimed = option.Copy();
        MapDistances(aimed, x => x <= s ? Progress(x) : atSwitch + (x - s) * (total - atSwitch) / (pathEnd - s));
        aimed.Orientation = theta;
        aimed.SwitchAt = atSwitch;
        // the completed path's last two points, its end at the ramped depth and the step down to probe depth there:
        // the ramp goes straight to probe depth at E
        if (aimed.WalkProfile is { Length: >= 2 } profile)
            aimed.WalkProfile = profile[..^2].Append(profile[^1]).ToArray();
        return aimed;
    }

    // Every distance along a ray mapped by f; infinite ones stay as they are.
    private static void MapDistances(Ray r, Func<double, double> f)
    {
        double F(double x) => double.IsFinite(x) ? f(x) : x;
        r.AnchorDistance = F(r.AnchorDistance);
        r.ExitDistance = F(r.ExitDistance);
        r.CappedAnchorDistance = F(r.CappedAnchorDistance);
        r.WalkLength = F(r.WalkLength);
        r.WalkEndDistance = F(r.WalkEndDistance);
        r.CapDistance = F(r.CapDistance);
        r.MidRegionLimit = F(r.MidRegionLimit);
        if (r.WalkProfile != null) r.WalkProfile = r.WalkProfile.Select(p => (F(p.Distance), p.Depth)).ToArray();
        if (r.DepthProfile != null) r.DepthProfile = r.DepthProfile.Select(p => (F(p.Distance), p.Depth)).ToArray();
        if (r.DepthSteps != null) r.DepthSteps = r.DepthSteps.Select(p => (F(p.Distance), p.Level)).ToArray();
        if (r.LevelEntry != null) r.LevelEntry = r.LevelEntry.Select(F).ToArray();
        if (r.LevelFinalEntry != null) r.LevelFinalEntry = r.LevelFinalEntry.Select(F).ToArray();
    }
}
