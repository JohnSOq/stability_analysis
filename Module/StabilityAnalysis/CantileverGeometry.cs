using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// Geometry the ray casting, the walk and the factorization share: which contour path a point lies on, the
/// convex hull exit, and the tip-side balance of the top layer around a cantilever's parts.
/// </summary>
internal static class CantileverGeometry
{
    // How close two stretches along a ray have to be to count as touching, in mm. Slice boundaries at
    // consecutive depths meet exactly only in exact arithmetic, so contact needs a little slack.
    internal const double SliceContactToleranceMm = 0.01;

    /// <summary>The path of contourAndHoles that contourPoint lies on, or nearest to.</summary>
    internal static Path64 PathContaining(Point64 contourPoint, Paths64 contourAndHoles)
    {
        Path64 best = null;
        double bestSqr = double.MaxValue;
        foreach (var path in contourAndHoles)
        {
            if (path == null || path.Count < 2)
                continue;
            for (int k = 0; k < path.Count; k++)
            {
                double dSqr = SegmentDistanceSqr(contourPoint, path[k], path[(k + 1) % path.Count]);
                if (dSqr < bestSqr)
                {
                    bestSqr = dSqr;
                    best = path;
                }
            }
        }
        return best;
    }

    /// <summary>
    /// The convex hull exit of a ray, in the contour's units: how far along the ray, from its origin, the ray stays
    /// within the convex hull of the point's own contour - where it leaves the hull, 0 where it never enters it. Not
    /// how far the contour reaches in the ray's direction anywhere across it: on a long straight wall that is the
    /// wall's far end, and a ray running along the wall at a slant curled all along its walk however wide the wall,
    /// the wider the further (tilted walls 2 to 60mm wide: the FE stops growing past 8 to 15mm, the model did not).
    /// </summary>
    /// <param name="hull">The contour's convex hull, anticlockwise - see ConvexHull.</param>
    internal static double ConvexHullExitAlong(Path64 hull, Point64 origin, double angle)
    {
        double dx = Math.Cos(angle), dy = Math.Sin(angle);
        double enter = double.NegativeInfinity, leave = double.PositiveInfinity;
        for (int k = 0; k < hull.Count; k++)
        {
            Point64 a = hull[k], b = hull[(k + 1) % hull.Count];
            double ex = b.X - a.X, ey = b.Y - a.Y;
            // inside is left of the edge: ex (o - a)y - ey (o - a)x + t (ex dy - ey dx) >= 0
            double at0 = ex * (double)(origin.Y - a.Y) - ey * (double)(origin.X - a.X), slope = ex * dy - ey * dx;
            if (slope == 0)
            {
                if (at0 < 0)
                    return 0;
            }
            else if (slope > 0)
                enter = Math.Max(enter, -at0 / slope);
            else
                leave = Math.Min(leave, -at0 / slope);
        }
        return leave >= enter && leave > 0 ? leave : 0;
    }

    /// <summary>A contour's convex hull, anticlockwise, without collinear points (Andrew's monotone chain).</summary>
    internal static Path64 ConvexHull(Path64 contour)
    {
        var points = contour.Distinct().OrderBy(p => p.X).ThenBy(p => p.Y).ToList();
        if (points.Count < 3)
            return new Path64(points);
        static double Cross(Point64 o, Point64 a, Point64 b) =>
            (double)(a.X - o.X) * (b.Y - o.Y) - (double)(a.Y - o.Y) * (b.X - o.X);
        var hull = new Point64[2 * points.Count];
        int n = 0;
        foreach (var p in points)
        {
            while (n >= 2 && Cross(hull[n - 2], hull[n - 1], p) <= 0)
                n--;
            hull[n++] = p;
        }
        for (int i = points.Count - 2, lower = n + 1; i >= 0; i--)
        {
            while (n >= lower && Cross(hull[n - 2], hull[n - 1], points[i]) <= 0)
                n--;
            hull[n++] = points[i];
        }
        return new Path64(hull.Take(n - 1));
    }

    /// <summary>The convex hull exit of every result's ray, in mm, for the contours' hulls built once each.</summary>
    internal static Func<int, double, double> ConvexHullExits(List<PointCantilevers> results, List<Path64> contourPaths, double mmPerUnit)
    {
        var exits = ConvexHullExitsFrom(contourPaths, mmPerUnit);
        return (i, angle) => exits(i, results[i].AnalysisPoint, angle);
    }

    /// <summary>
    /// The convex hull exit from any point, in mm: how far a line from it in a direction stays within the convex hull
    /// of a result's contour - see ConvexHullExitAlong - for the contours' hulls built once each.
    /// </summary>
    internal static Func<int, Point64, double, double> ConvexHullExitsFrom(List<Path64> contourPaths, double mmPerUnit)
    {
        var hulls = new Dictionary<Path64, Path64>(ReferenceEqualityComparer.Instance);
        return (i, from, angle) =>
        {
            if (!hulls.TryGetValue(contourPaths[i], out var hull))
                hulls[contourPaths[i]] = hull = ConvexHull(contourPaths[i]);
            return hull.Count < 3 ? 0 : ConvexHullExitAlong(hull, from, angle) * mmPerUnit;
        };
    }

    private static double SegmentDistanceSqr(Point64 p, Point64 a, Point64 b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y;
        double lengthSqr = dx * dx + dy * dy;
        double t = lengthSqr <= 0 ? 0 : Math.Clamp(((p.X - a.X) * dx + (p.Y - a.Y) * dy) / lengthSqr, 0.0, 1.0);
        double ex = p.X - (a.X + t * dx), ey = p.Y - (a.Y + t * dy);
        return ex * ex + ey * ey;
    }

    /// <summary>
    /// The share a cantilever keeps of what a part of the top layer drives, from the material around that part's
    /// middle. Along each ray the top layer has two parts: the overhang, from the free edge to where the cantilever
    /// ends, and the anchor region beyond, on to the contour; across the layer the line through the cantilever's end,
    /// parallel to the edge, splits the two. A cantilever walked down a wall ends at the contour or past it, and then
    /// the whole region is overhang. From the middle of either part - see RegionMiddles - a fan runs to the region's
    /// contour, and each reach is weighed along the inward normal: towards the anchor into A, towards the tip into T.
    /// The anchor region's fan stops at the anchor region boundary on its tip side, where the overhang begins. The
    /// overhang's runs on past the anchor region boundary on its anchor side, into the anchor region: all of that holds
    /// the overhang down. Stopped at the anchor region boundary, a ring round a hole had nothing on its anchor side but
    /// the anchor region boundary's straight line, while its tip side wraps round the hole, and the half cones'
    /// overhangs standing on the plate kept 0.73 of their shrinkage where the FE has them at their 2D sections' level.
    ///
    /// Where A holds at least as much the cantilever keeps all of it. On any straight extrusion - a finger, a knee, a
    /// wall - the tip side mirrors the overhang's own anchor side across a line parallel to the edge and the anchor
    /// region's two sides mirror each other, so A >= T for every ray, oblique ones too, and nothing changes. Around a
    /// dome the ring wraps round the tip's side instead, the material there shrinking with the overhang pulls it
    /// inwards, and the cantilever keeps 2A / (A + T).
    ///
    /// Taken twice per ray: around the middle of the overhang, for the curl moment
    /// (FactorizedCantilever.OverhangRegionFactor), and around the middle of the anchor region, for the anchor's motion
    /// that region drives (FactorizedCantilever.AnchorRegionFactor).
    /// </summary>
    /// <param name="fan">Direction and reach in mm to the region's contour, from the part's middle; all 0 where the
    /// middle lies outside the region.</param>
    /// <param name="normal">The inward normal's direction: from the free edge into the part.</param>
    /// <param name="distanceToAnchorRegionBoundary">How far behind the middle, along the normal towards the tip, the
    /// fan stops: the anchor region's distance from the anchor region boundary; nowhere for the overhang's fan.</param>
    internal static double RegionFactor(IEnumerable<(double direction, double reach)> fan, double normal,
        double distanceToAnchorRegionBoundary = double.PositiveInfinity)
    {
        double towardsAnchor = 0, towardsTip = 0;
        foreach (var (direction, reach) in fan)
        {
            double along = Math.Cos(direction - normal), r = reach;
            if (along < 0)
                r = Math.Min(r, distanceToAnchorRegionBoundary / -along);
            double c = along * r;
            if (c > 0) towardsAnchor += c; else towardsTip -= c;
        }
        return towardsTip <= towardsAnchor ? 1.0 : 2 * towardsAnchor / (towardsAnchor + towardsTip);
    }

    /// <summary>
    /// Where the middles of the ray's two parts of the top layer lie along the ray from the analysis point, in mm - see
    /// RegionFactor - with the anchor region's distance from the anchor region boundary along the normal. The
    /// overhang's middle is halfway between the edge and the anchor region boundary across the layer: the edge lies
    /// inset / cos back along a ray at that angle to the normal, which is exact on a straight edge, where the lever's
    /// own contourDistanceBeforeAnalysisPoint is held short for rays running near it. The anchor region's middle is NaN
    /// where the ray has no anchor region.
    /// </summary>
    internal static (double overhangMiddle, double anchorRegionMiddle, double anchorRegionMiddleToBoundary) RegionMiddles(Cantilever ray, double normal,
        double inset, double contourDistanceBeforeAnalysisPoint)
    {
        double end = ray.LengthBeforeLayerExit;
        double cos = Math.Cos(ray.Angle - normal);
        double behindPoint = cos > MinNormalCosine ? inset / cos : contourDistanceBeforeAnalysisPoint;
        double overhangMiddle = 0.5 * (end - behindPoint);
        double anchorRegionEnd = Math.Min(ray.LayerExitDistance, end + ray.MaxAnchorRegionLength);
        if (!(end < anchorRegionEnd - AnchorRegionBoundaryToleranceMm))
            return (overhangMiddle, double.NaN, double.NaN);
        double anchorRegionMiddle = 0.5 * (end + anchorRegionEnd);
        return (overhangMiddle, anchorRegionMiddle, (anchorRegionMiddle - end) * cos);
    }

    /// <summary>The inward normal's direction and the analysis point's offset in mm, from the contour point; the ray's
    /// own direction and no offset where there is no contour point.</summary>
    internal static (double normal, double offset) InwardNormal(Point64 origin, Point64? contourPoint, double angle, double mmPerUnit)
    {
        if (contourPoint is not { } c || (c.X == origin.X && c.Y == origin.Y))
            return (angle, 0.0);
        return (Math.Atan2(origin.Y - c.Y, origin.X - c.X), Math.Sqrt(Clipper.DistanceSqr(origin, c)) * mmPerUnit);
    }

    // A ray at least this far off the edge's tangent finds the edge offset / cos behind its analysis point.
    private const double MinNormalCosine = 1e-3;

    // A cantilever ending this close to the contour leaves no anchor region.
    private const double AnchorRegionBoundaryToleranceMm = 1e-5;
}
