using Clipper2ZLib;

namespace StabilityAnalysis;

internal static class LayerPreparation
{
    // A contour point needs no stability analysis at all when the material below it falls away no steeper
    // than this angle, measured from horizontal - the classic self-supporting limit. The probe depth only
    // selects which tracked layer the angle is measured against; the criterion itself is the angle, so it
    // does not shift when the layer height changes which depths the tracker happens to hold.
    private const double FullyStableWallAngleDeg = 45;

    internal const double FullyStableCheckDepthMm = 0.2;

    // How far in from its contour point, along the inward normal, a point is analysed from, mm.
    private const double AnalysisPointInsetMm = 0.3;

    // The first part of a layer's analysis: everything that reads only the layer's own graded levels - and, with interior
    // points, the slice of the analysed layer before.
    internal static PreparedLayer Prepare(Paths64 topLayer, (double depth, Paths64 contour)? fullyStableCheck, Paths64? analysedBefore = null)
    {
        var topLayerRegions = LayerRegion.Of(topLayer);

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var prepared = new PreparedLayer();
        var perRegion = prepared.PerRegion;
        var interiorPoints = analysedBefore != null
            ? InteriorPointsByRegion(topLayer, topLayerRegions, analysedBefore) : null;
        foreach (LayerRegion topLayerRegion in topLayerRegions)
        {
            //Compute contour points and inner normal at those points
            var contourPoints = new List<ContourPoint>();
            foreach (var path in topLayerRegion.ContourAndHoles)
            {
                //sample the whole contour at a fixed spacing, keeping every sharp corner
                var contourSamples = ContourSampler.Sample(path);
                contourPoints.AddRange(contourSamples);
            }
            // after the contour's own: the points inside it, where its area is new - see InteriorPointsByRegion
            int contourCount = contourPoints.Count;
            if (interiorPoints != null && interiorPoints.TryGetValue(topLayerRegion.Index, out var inside))
                contourPoints.AddRange(inside);

            PointResult[] stabilityRegionValues = new PointResult[contourPoints.Count];

            //preliminary per-point check: points that are already fully stable get resolved directly; everything
            //else is collected (with its original contour point index) so the ray casts can be batched across the set.
            var analysisPoints = new List<AnalysisPoint>();
            var tooThin = new bool[contourPoints.Count];
            for (int i = 0; i < contourPoints.Count; i++)
            {
                var (contourPoint, inwardNormal) = contourPoints[i];
                if (i >= contourCount)
                {
                    analysisPoints.Add(new AnalysisPoint(contourPoint, i)); // analysed where it lies: no wall under it to stand on
                    continue;
                }
                var analysisPoint = PlaceAnalysisPoint(contourPoint, inwardNormal, fullyStableCheck, topLayerRegion, AnalysisPointInsetMm, FullyStableWallAngleDeg, out bool fullyStablePoint, out bool pointTooThin);
                tooThin[i] = pointTooThin;
                if (fullyStablePoint)
                {
                    // at its contour point, as every analysed point is, and marked: a wall steep enough to hold itself
                    stabilityRegionValues[i] = PointResult.At(contourPoint, inwardNormal, 0, 0, topLayerRegion.Index, i, fullyStable: true);
                }
                else
                {
                    analysisPoints.Add(new AnalysisPoint(analysisPoint, i));
                }
            }

            if (analysisPoints.Count > 0)
                prepared.RegionGrids[topLayerRegion.Index] = new EdgeGrid(topLayerRegion.ContourAndHoles);
            perRegion.Add(new RegionPoints(topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints, tooThin));
        }
        return prepared;
    }

    /// <summary>
    /// The points inside the layer's regions where its area is new since the analysed layer before, by region index -
    /// see InteriorPointsOf. Taken once from the whole slice, each point given to the innermost region whose contour
    /// holds it - as LayerRegion gives a hole to the smallest contour holding it - and kept clear of the contour points
    /// of every region.
    /// </summary>
    private static Dictionary<int, List<ContourPoint>> InteriorPointsByRegion(Paths64 layer,
        List<LayerRegion> regions, Paths64 analysedBefore)
    {
        var byRegion = new Dictionary<int, List<ContourPoint>>();
        var contour = new List<ContourPoint>();
        foreach (var region in regions)
            foreach (var path in region.ContourAndHoles)
            {
                var samples = ContourSampler.Sample(path);
                contour.AddRange(samples);
            }
        var found = InteriorPointsOf(Clipper.Difference(layer, analysedBefore, FillRule.NonZero), contour);
        if (found.Count == 0)
            return byRegion;
        // innermost first: the smallest contour holding a point is the region it lies in
        var outers = regions.Select(r => (r.Index, contour: r.ContourAndHoles[0], bounds: Clipper.GetBounds(r.ContourAndHoles[0]),
            area: Math.Abs(Clipper.Area(r.ContourAndHoles[0])))).OrderBy(o => o.area).ToList();
        foreach (var p in found)
            foreach (var o in outers)
                if (p.Point.X >= o.bounds.left && p.Point.X <= o.bounds.right && p.Point.Y >= o.bounds.top && p.Point.Y <= o.bounds.bottom
                    && Clipper.PointInPolygon(p.Point, o.contour) == PointInPolygonResult.IsInside)
                {
                    (byRegion.TryGetValue(o.Index, out var list) ? list : byRegion[o.Index] = new List<ContourPoint>()).Add(p);
                    break;
                }
        return byRegion;
    }

    /// <summary>
    /// The points inside the new area of a layer since the analysed layer before - see
    /// StabilityAnalysisSettings.InteriorPoints: on a world grid at the contour's point spacing, so the points of
    /// layers above one another line up, each at least InteriorPointClearance of the spacing from every point of the
    /// contour, which stands for the area along it. Found row by row on the grid, the new area's edges crossing each
    /// row once. With no inward normal: the grid point is where it is analysed from.
    /// </summary>
    private static List<ContourPoint> InteriorPointsOf(Paths64 fresh,
        IReadOnlyList<ContourPoint> contour)
    {
        var found = new List<ContourPoint>();
        if (fresh.Count == 0)
            return found;
        long step = (long)Math.Round(ContourSampler.ContourPointSpacingMm / StabilityAnalyser.MmPerClipperUnit);
        double clearance = InteriorPointClearance * step;
        var near = new Dictionary<(long, long), List<Point64>>();
        foreach (var (p, _) in contour)
        {
            var key = (Math.DivRem(p.X, step).Quotient - (p.X < 0 ? 1 : 0), Math.DivRem(p.Y, step).Quotient - (p.Y < 0 ? 1 : 0));
            (near.TryGetValue(key, out var list) ? list : near[key] = new List<Point64>()).Add(p);
        }
        bool Clear(long x, long y)
        {
            long cx = Math.DivRem(x, step).Quotient - (x < 0 ? 1 : 0), cy = Math.DivRem(y, step).Quotient - (y < 0 ? 1 : 0);
            for (long a = cx - 1; a <= cx + 1; a++)
                for (long b = cy - 1; b <= cy + 1; b++)
                    if (near.TryGetValue((a, b), out var list))
                        foreach (var q in list)
                            if ((double)(q.X - x) * (q.X - x) + (double)(q.Y - y) * (q.Y - y) < clearance * clearance)
                                return false;
            return true;
        }
        var bounds = Clipper.GetBounds(fresh);
        long FirstOnGrid(long v) => (long)Math.Ceiling((double)v / step) * step;
        var crossings = new List<double>();
        for (long y = FirstOnGrid(bounds.top); y <= bounds.bottom; y += step)
        {
            crossings.Clear();
            foreach (var path in fresh)
                for (int k = 0; k < path.Count; k++)
                {
                    var (a, b) = (path[k], path[(k + 1) % path.Count]);
                    if ((a.Y <= y) != (b.Y <= y))
                        crossings.Add(a.X + (double)(y - a.Y) * (b.X - a.X) / (b.Y - a.Y));
                }
            crossings.Sort();
            for (int c = 0; c + 1 < crossings.Count; c += 2) // even-odd: the new area's outlines do not overlap
                for (long x = FirstOnGrid((long)Math.Ceiling(crossings[c])); x <= crossings[c + 1]; x += step)
                    if (Clear(x, y))
                        found.Add(new ContourPoint(new Point64(x, y), default));
        }
        return found;
    }

    // How far from every point of the contour a point inside it lies at least, as a share of the point spacing.
    private const double InteriorPointClearance = 0.75;

    /// <summary>
    /// Where a contour point is analysed from - a little inside the contour, along its inward normal - or, where the
    /// wall under it is at least stableAngleDeg steep, the point itself, flagged fully stable.
    /// </summary>
    /// <param name="fullyStableCheck">
    /// The level the fully stable test reads, and its depth: the one closest to FullyStableCheckDepthMm. Nothing
    /// depends on hitting that depth exactly, since the offset below is derived from the depth actually probed.
    /// </param>
    /// <param name="stableAngleDeg">
    /// Wall angle in degrees from horizontal at or above which a point counts as fully stable. 90 accepts
    /// only a vertical or inward-leaning wall, 45 the classic self-supporting limit.
    /// </param>
    private static Point64 PlaceAnalysisPoint(Point64 contourPoint, Point64 inwardNormal,
        (double depth, Paths64 contour)? fullyStableCheck, LayerRegion layerRegion, double inset,
        double stableAngleDeg, out bool fullyStablePoint, out bool tooThin)
    {
        Point64 testPoint;

        // Fully stable means the material under this point falls away no steeper than stableAngleDeg. A wall
        // at that angle has receded inwards by depth/tan(angle) once it is depth below the surface, so probe
        // exactly there: if that point still sits on material, the real wall is at least as steep.
        // Deriving the offset from the depth of the entry actually probed is what keeps the criterion
        // independent of the layer height - the same wall passes or fails whether the nearest tracked depth
        // is 0.18 or 0.21mm, because the required offset moves with it. Only a curved wall is sensitive to
        // the probe depth at all, which is why picking the nearest entry rather than interpolating is enough.
        // No tracked depth below the surface: the tracker cannot answer the question, so send the point to
        // the full analysis rather than declaring it stable on no evidence.
        if (fullyStableCheck is { } check)
        {
            var (probeDepth, probeLayer) = check;
            double stableOffset = probeDepth / Math.Tan(stableAngleDeg * Math.PI / 180.0);
            testPoint = contourPoint + new Point64(inwardNormal, stableOffset);
            // A wall thinner than stableOffset ends before testPoint however steep it is, so the point is tested once
            // more halfway in: a 0.2mm cap leaning 5 degrees failed at 0.2mm and was analysed from behind it, where its
            // switches, read as solid sections, took the point to -0.003.
            if (!IsPointOutsideContour(testPoint, probeLayer)
                || !IsPointOutsideContour(contourPoint + new Point64(inwardNormal, stableOffset / 2), probeLayer))
            {
                fullyStablePoint = true;
                tooThin = false;
                return contourPoint;
            }
        }

        //find a point with a small offset which is inside the contour
        bool pointOutside;
        int reductionCount = 0;
        do
        {
            testPoint = contourPoint + new Point64(inwardNormal, inset);
            pointOutside = IsPointOutsideContour(testPoint, layerRegion.ContourAndHoles);
            if (pointOutside)
                inset *= 0.66;
            reductionCount++;

        } while (pointOutside && reductionCount < 5);

        if (pointOutside) //just return the contour point, no offset possible
        {
            fullyStablePoint = false;
            tooThin = true;
            return contourPoint;
        }

        fullyStablePoint = false;
        tooThin = false;
        return testPoint;

    }

    private static bool IsPointOutsideContour(Point64 point, Paths64 paths)
    {
        int insideCount = 0;

        foreach (var path in paths)
        {
            if (path == null || path.Count < 3) continue;

            var pip = Clipper.PointInPolygon(point, path);

            if (pip == PointInPolygonResult.IsOn)
            {
                // boundary policy: point is not outside
                return false;
            }

            if (pip == PointInPolygonResult.IsInside)
                insideCount++;
        }

        // EvenOdd: odd = inside filled region, even = outside
        return (insideCount % 2) == 0;
    }
}
