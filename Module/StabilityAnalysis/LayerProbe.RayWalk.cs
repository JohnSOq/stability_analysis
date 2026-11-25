using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
    private int SliceIndexNearestDepth(double depth)
    {
        int best = 0;
        double bestDelta = Math.Abs(_sliceDepth[0] - depth);
        for (int i = 1; i < _sliceDepth.Length; i++)
        {
            double delta = Math.Abs(_sliceDepth[i] - depth);
            if (delta < bestDelta) { bestDelta = delta; best = i; }
        }
        return best;
    }

    // Indices of the slices to probe, shallowest first, spaced at least the given distance apart; the deepest
    // slice whatever the spacing, every slice for a non-positive distance.
    private int[] SliceVisitOrder(double minSpacingMm)
    {
        var order = new List<int>();
        double lastDepth = double.NegativeInfinity;
        for (int s = _sliceDepth.Length - 1; s >= 0; s--)
        {
            if (s == 0 || minSpacingMm <= 0 || _sliceDepth[s] - lastDepth >= minSpacingMm - 1e-9)
            {
                lastDepth = _sliceDepth[s];
                order.Add(s);
            }
        }
        return order.ToArray();
    }

    // ------------------------------------------------------------------------------------------------------
    // Each step down, on the slice's own boundary
    // ------------------------------------------------------------------------------------------------------
    //
    // A cell only says whether its centre lies in a slice, and where a slice's boundary runs at a shallow angle
    // to the ray - a ray walking down a tilted wall almost along it - that puts its crossing several cells off.
    // Whether the next slice down still touches the stretch reached so far, and how far it carries on, decides
    // where the walk stops, and one slice more or less there moves the lever's end by millimetres. So each step
    // is taken on the slice's boundary itself, within CantileverGeometry.SliceContactToleranceMm; the cells only
    // point to where the slice first begins along the ray.

    /// <summary>
    /// Of the stretches along the ray that the slice holds and that begin no later than limit (mm): whether
    /// there are any, and where the last of them ends. Looked at from the limit: inside the slice there, that
    /// stretch runs on to the next boundary ahead; outside it, the last one ended at the nearest boundary behind.
    /// </summary>
    private bool ExactReach(EdgeGrid slice, Point64 origin, double dx, double dy, double limitMm, double lengthMm, out double reachMm)
    {
        reachMm = 0;
        double p = limitMm / _mmPerUnit, px = origin.X + dx * p, py = origin.Y + dy * p;
        double ahead = slice.NextCrossing(px, py, dx, dy, lengthMm / _mmPerUnit - p, out bool entering);
        if (!double.IsPositiveInfinity(ahead) && !entering)
        {
            reachMm = limitMm + ahead * _mmPerUnit;
            return true;
        }
        double behind = slice.NextCrossing(px, py, -dx, -dy, p, out bool enteringBackwards);
        if (double.IsPositiveInfinity(behind))
        {
            // No boundary between the origin and the limit: the slice holds all of it, or none. Rare enough to
            // look up.
            if (!slice.Inside(px, py))
                return false;
            reachMm = lengthMm;
            return true;
        }
        if (!enteringBackwards)
        {
            // Inside at the limit with no boundary ahead: the stretch runs out to the end of the ray.
            reachMm = lengthMm;
            return true;
        }
        reachMm = limitMm - behind * _mmPerUnit;
        return true;
    }

    /// <summary>
    /// Where the walk goes on in this slice, at positionMm along the ray so far: there still, where the slice holds
    /// that position - the wall dropping straight down, whatever joins it from the side; where it does not, where
    /// the slice's material begins further along, up to limitMm - the wall leaning out; still there as well where
    /// the material behind reaches the position within the contact tolerance. NaN where none of these: the wall has
    /// turned back towards the free edge, and the walk ends. Looked at a little past the position, so a wall
    /// dropping straight down holds it.
    /// </summary>
    private double ExactConnectedEntry(EdgeGrid slice, Point64 origin, double dx, double dy, double positionMm, double limitMm, double lengthMm)
    {
        double q = positionMm + WalkProbeMm, qu = q / _mmPerUnit, qx = origin.X + dx * qu, qy = origin.Y + dy * qu;
        double ahead = slice.NextCrossing(qx, qy, dx, dy, lengthMm / _mmPerUnit - qu, out bool entering);
        bool inside = double.IsPositiveInfinity(ahead) ? slice.Inside(qx, qy) : !entering;
        if (inside)
            return positionMm;
        if (!double.IsPositiveInfinity(ahead) && q + ahead * _mmPerUnit <= limitMm)
            return q + ahead * _mmPerUnit;
        double back = slice.NextCrossing(qx, qy, -dx, -dy, qu, out _);
        return !double.IsPositiveInfinity(back) && q - back * _mmPerUnit >= positionMm - CantileverGeometry.SliceContactToleranceMm
            ? positionMm : double.NaN;
    }

    // How far past the walk's position the slice is looked at: well inside the contact tolerance.
    private const double WalkProbeMm = CantileverGeometry.SliceContactToleranceMm / 2;

    /// <summary>
    /// Lengthens the cantilever of rays that sit on a thin tilted wall carrying on down past the top contour,
    /// by walking that wall down. Fills Cantilever.WalkLength and WalkDepth; nothing else.
    ///
    /// Such a ray crosses the wall, leaves the top contour after as far as the wall is thick, and has reached
    /// only as deep as that crossing lets it - on a 2mm wall at 30 degrees, 1.15mm at 2mm. Its cantilever then
    /// pivots at the inner face of the wall. The part does not: the wall runs on down and inwards to its base,
    /// and seen from the side it is one solid lever of that whole height. The FE says so too - a 30 degree
    /// hollow cone deflects the same from 2mm to 8mm of wall, while the model, pivoting at the wall, gave the
    /// 2mm one a fifth of the 8mm.
    ///
    /// Candidates are all rays whose reached depth region runs out to the top contour and that stopped above
    /// the deepest level of the graded levels - as deep as the part goes within the max probe depth. From the
    /// stretch of the ray inside the slice at its own depth, step one slice deeper at a time through
    /// overlapping material, and note where along the ray the material at each depth begins. That entry
    /// distance is the lever to a pivot at that depth. How deep the walk got is the ray's ReachedDepth, which
    /// picks the spider; where along the ray it reached each depth is its WalkProfile.
    ///
    /// Only material touching the stretch the walk stands on carries it on: a separate piece further back along the
    /// ray - another plate under the point, with powder between - is not where the wall goes. Where the slice holds
    /// the walk's position the wall drops straight down there, whatever joins it from the side - a lower finger
    /// growing out of the stem the walk is going down; where it does not, the wall leans out to where the slice's
    /// material begins further along. The walk is unidirectional: it ends where neither holds, the wall having turned
    /// back towards the free edge - a bend; a curved path switches it from there. The convex hull exit does not stop
    /// the walk: where the ray, from the analysis point, leaves the convex hull of the point's contour - see
    /// CantileverGeometry.ConvexHullExitAlong. A ring's hull is its whole disc, so the ray crossing its wall walks down
    /// inside its convex hull exit; a finger's hull goes no further in that direction than the finger's own inner face,
    /// so a finger's walk runs on under powder past it. Only the top layer shrinks, so the cantilever's curling part
    /// ends where the walk exceeds the convex hull exit, but not before the ray's exit - see RayWalk.Finish. The curl
    /// end marks that end, Cantilever.CurlEndDistance.
    /// </summary>
    /// <param name="contourPaths">Per result, the contour path its analysis point was sampled from.</param>
    public void WalkRays(List<PointCantilevers> results, List<Path64> contourPaths, double rayWalkSliceStepMm)
    {
        double rayBoundMm = RayBoundMm;
        if (_sliceDepth.Length == 0 || _levelDepth.Length == 0)
            return;
        double tol = CantileverGeometry.SliceContactToleranceMm;
        double deepestLevel = _levelDepth[0];
        var visitOrder = SliceVisitOrder(rayWalkSliceStepMm);
        var convexHullExits = CantileverGeometry.ConvexHullExits(results, contourPaths, _mmPerUnit);

        for (int i = 0; i < results.Count; i++)
        {
            if (contourPaths[i] == null)
                continue;
            var origin = results[i].AnalysisPoint;
            foreach (var ray in results[i].Rays)
            {
                if (!ray.HoldsDepthToLayerExit || ray.DepthBeforeLayerExit <= 0 || ray.DepthBeforeLayerExit >= deepestLevel - CantileverGeometry.SliceContactToleranceMm)
                    continue;
                double convexHullExit = Math.Min(convexHullExits(i, ray.Angle), rayBoundMm);

                var (dx, dy) = RayDirection(ray.Angle);
                int seedSlice = SliceIndexNearestDepth(ray.DepthBeforeLayerExit);
                if (!ExactReach(_layerGrid(_sliceLayer[seedSlice]), origin, dx, dy, ray.AnchorDistance + tol, rayBoundMm, out double reach))
                    continue;
                var trace = new RayWalk(ray.AnchorDistance, ray.DepthBeforeLayerExit);

                foreach (int s in visitOrder)
                {
                    double depth = _sliceDepth[s];
                    if (!(depth > trace.Depth + 1e-9))
                        continue;

                    // Only material touching the stretch the walk stands on carries it on - see
                    // WalkRays: straight down where the slice holds the walk's position,
                    // out to where its material begins further along where it does not, and the walk ends where
                    // neither - the wall turning back.
                    var slice = _layerGrid(_sliceLayer[s]);
                    if (!ExactReach(slice, origin, dx, dy, reach + tol, rayBoundMm, out double nextReach) || nextReach < trace.Entry - tol)
                        break; // the wall ends here
                    double nextEntry = ExactConnectedEntry(slice, origin, dx, dy, trace.Entry, nextReach + tol, rayBoundMm);
                    if (double.IsNaN(nextEntry))
                        break;

                    if (!trace.Step(nextEntry, depth))
                        break; // the wall turns back: the walk ends at its first bend
                    reach = nextReach;
                }

                trace.Finish(ray, convexHullExit, _levelDepth, rayWalkSliceStepMm);
            }
        }
    }

    // Depth spacing of the slices probed when checking whether a ray connects downwards to its anchor.
    // Finer costs more Clipper passes; coarser risks breaking the contact chain on a steeply tilted thin
    // wall, where the wall shifts sideways by more than its own thickness between probed slices.
    internal const double RayWalkSliceStepMm = 0.1;
}
