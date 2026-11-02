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
        /// deflection stays, of two alike the one turned least from its own ray. An option within half a step of a
        /// direct ray other than its own goes where that ray alone leaves no higher deflection, the direction having
        /// its cantilever already; where the option is the better one, both stay. A direct ray running along a thin
        /// wall's flared top, over skin alone, otherwise stood for its direction while the switches beside it went down
        /// the wall: on the DAP demo print a point on such a fin read 13.2 instead of 0.047. Leaving the ray out instead
        /// took the solid and hollow cones' low points 2-5 points further from the FE. A ray short of probe depth with an
        /// option left is completed on one of them, never left out.
        /// </summary>
        /// <param name="rays">The point's rays, in the order their groups are aimed.</param>
        /// <param name="contribution">A cantilever's share of the point's system - see SwitchesByDeflection.</param>
        public List<SwitchGroup> Aim(List<SwitchGroup> groups, Dictionary<Ray, int> groupOf, IReadOnlyList<Ray> rays,
            PointRays point, Func<double, double> contourBound, Func<FactorizedRay, (double[] stiffness, double[] load)> contribution)
        {
            var aimed = new Dictionary<int, List<Ray>>();
            var own = new Dictionary<int, double>();
            foreach (var ray in rays)
                if (groupOf.TryGetValue(ray, out int g) && !aimed.ContainsKey(g))
                {
                    aimed[g] = groups[g].Options.Select(o => Aimed(o, point.AnalysisPoint, contourBound)).ToList();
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
                if (point.Rays.Any(d => !ReferenceEquals(d, groups[g1].Default) && Off(r1.Orientation, d.Orientation) < halfStep
                                        && !(alone[r1] < AloneDirect(d))))
                    drop.Add(r1);

            return groups.Select((group, g) => new SwitchGroup(group.Default,
                aimed[g].Where(r => !drop.Contains(r)).ToList(), group.Default == null)).ToList();
        }

        /// <summary>
        /// A switch option as its cantilever: aimed from A at its path anchor E where Reaims says the path runs on down
        /// a shell, its profile mapped onto A-E by how far each point has come toward E - see TowardAnchor - and its
        /// exit and curl cap taken along A-E; otherwise as it is, along its own ray to the switch and on along its
        /// path - a pin, or a body the path curves round. One with E within a cell of A also stays as it is.
        /// </summary>
        private Ray Aimed(Ray option, Point64 origin, Func<double, double> contourBound)
        {
            if (double.IsNaN(option.PathAnchorX) || !Reaims(option))
                return option;
            double ax = origin.X * Accuracy, ay = origin.Y * Accuracy;
            double dx = option.PathAnchorX - ax, dy = option.PathAnchorY - ay;
            if (Math.Sqrt(dx * dx + dy * dy) < _settings.AnchorPathCellMm)
                return option;
            double theta = Math.Atan2(dy, dx);
            if (TowardAnchor(option, ax, ay, theta) is not { } aimed)
                return option;
            // where the top layer ends and the curl stops are not mapped: an option's oblique chord through a ring stays
            // in it far longer than A-E does
            aimed.ExitDistance = _grid.ExitAlong(origin, theta, _topLayer);
            double pathEnd = aimed.WalkProfile is { Length: > 0 } walk ? walk[^1].Distance : aimed.EndDistance;
            aimed.CapDistance = Math.Max(Math.Min(pathEnd, contourBound(theta)), aimed.ExitDistance);
            return aimed;
        }

        /// <summary>
        /// Whether an option is aimed at its path anchor E. With E in the top layer, where the material under it reaches
        /// the probe depth: anywhere in E's cell or the cells around it - E is only known to its cell, and the field's
        /// cells take in what only touches them - read off the depth map at its own resolution. A pin or a wall under an
        /// overhang ends at E without reaching down there, and the path to it curves round. With E outside the top
        /// layer, where its paths leave the top layer at its edge toward E - a shell carrying them on down - and not
        /// through one spot inside it, a pin's or strut's top - see AnchorPathField.LayerDistances.DepartsAtEdge. A
        /// window of one layer has nothing under its top to tell them apart: aimed.
        /// </summary>
        private bool Reaims(Ray option)
        {
            if (_fields.Count < 2)
                return true;
            var top = _fields[^1];
            double ex = option.PathAnchorX, ey = option.PathAnchorY;
            if (!float.IsPositiveInfinity(top.DistanceAt(ex, ey)))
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
                return deepest >= _grid.DeepestLevelDepth - RayGeometry.SliceContactToleranceMm;
            }
            return top.DepartsAtEdge(ex, ey) == true;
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
