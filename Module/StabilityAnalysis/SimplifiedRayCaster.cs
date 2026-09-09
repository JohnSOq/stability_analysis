using Clipper2ZLib;
using Microsoft.VisualBasic;

namespace StabilityAnalysis;

public class SimplifiedRayCaster
{
    private readonly double Clipper2MMSCale;
    private readonly double MM2ClipperScale;

    public SimplifiedRayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
        MM2ClipperScale = 1.0/clipper2MmsCale;
    }


    public Point64 CheckRankOfPointAndComputeOfsettedAnalysisPoint(Point64 contourPoint, Point64 inwardNormal,
        List<(double, Paths64)> depthLayers, LayerRegion layerRegion, double contourOffset, double maxUnstableDept, out bool fullyStablePoint,out bool structureTooThin)
    {
        Point64 testPoint;
        //check whether point is also inside stable layer
        var stableLayer = depthLayers.First(t=>t.Item1<maxUnstableDept).Item2;
        testPoint = contourPoint + new Point64(inwardNormal, 0.01); //apply minimum offset to avoid numerical issues
        bool OriginNeedsAnalysis = IsPointOutsideContour(testPoint, stableLayer);
        if (!OriginNeedsAnalysis)
        {
            fullyStablePoint = true;
            structureTooThin = false;
            return contourPoint;
        }

        //find a point with a small offset which is inside the contour
        bool pointOutside = true;
        int reductionCount = 0;
        do
        {
            testPoint = contourPoint + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, layerRegion.ContourAndHoles);
            if (pointOutside)
                contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside && reductionCount < 5);

        if (pointOutside) //just return the contour point, no offset possible
        {
            fullyStablePoint = false;
            structureTooThin = true;
            return contourPoint;
        }

        fullyStablePoint = false;
        structureTooThin = false;
        return testPoint;

    }


    /// <summary>
    /// Casts a fan of rays from every analysis point. depthLayers and layerRegion are shared by all points;
    /// only the ray-cast origin varies per entry. The result at index i corresponds to analysisPoints[i].
    ///
    /// Every (point, direction) ray is batched into a handful of Clipper64.Execute calls:
    ///  - one Execute for the top-layer-contour intersection, across ALL points and ALL rays at once;
    ///  - one Execute per depth layer for the "find the nearest mid layer" search, across only the rays that
    ///    are still unresolved at that depth, so each ray drops out once it gets its first hit.
    /// Total Execute calls is O(depthLayers.Count), independent of how many points/rays are being cast,
    /// instead of O(pointCount * rayCount * depthLayers.Count) for a ray-at-a-time implementation.
    ///
    /// To recover which output segment belongs to which (point, ray) pair after batching, every ray's
    /// endpoints are tagged with a unique id in Point64.Z (requires the Clipper2Z/USINGZ build), and a
    /// ZCallback propagates that id onto any newly created intersection point.
    /// </summary>
    public List<RankedRayCastResult> ComputeRankedRaysInAllDirections(List<Point64> analysisPoints, List<(double, Paths64)> depthLayers, LayerRegion layerRegion,
         double maxRayLengths, int rayCount)
    {
        int pointCount = analysisPoints.Count;
        var results = new List<RankedRayCastResult>(pointCount);
        if (pointCount == 0)
            return results;

        int rayTagCount = pointCount * rayCount;
        double angleStep = Math.PI * 2 / rayCount;

        // tag = pointIndex * rayCount + rayIndex + 1 (1-based so 0 is free to mean "clip-side / untagged point")
        var rayOrigin = new Point64[rayTagCount];
        var connectedRayEnd = new Point64[rayTagCount];
        var firstContourIntersection = new double[rayTagCount];

        // --- Step 1: intersect every (point, direction) ray with the top-layer contour, batched in chunks ---
        var topRays = new List<(long tag, Point64 origin, Point64 end)>(rayTagCount);
        for (int p = 0; p < pointCount; p++)
        {
            var origin = analysisPoints[p];
            for (int r = 0; r < rayCount; r++)
            {
                long tag = p * (long)rayCount + r + 1;
                var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), r * angleStep);
                var rayVector = new Point64(rayDirection, maxRayLengths);

                var taggedOrigin = new Point64(origin.X, origin.Y, tag);
                var end = new Point64(origin.X + rayVector.X, origin.Y + rayVector.Y);
                rayOrigin[tag - 1] = taggedOrigin;

                topRays.Add((tag, taggedOrigin, end));
            }
        }

        // The first output segment whose start coincides with the ray origin; rays with no such
        // segment keep connectedEnd == origin, i.e. distance 0.
        for (int i = 0; i < rayTagCount; i++)
            connectedRayEnd[i] = rayOrigin[i];
        var topResolved = new bool[rayTagCount];
        StreamChunkedIntersections(layerRegion.ContourAndHoles, topRays, ChunkSizeLongRays, (tag, path) =>
        {
            int ix = (int)(tag - 1);
            if (topResolved[ix]) return;
            if (Clipper.DistanceSqr(path[0], rayOrigin[ix]) < ConnectedEndpointToleranceSqr)
            {
                connectedRayEnd[ix] = path[1];
                topResolved[ix] = true;
            }
        });

        for (int i = 0; i < rayTagCount; i++)
        {
            firstContourIntersection[i] = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[i], connectedRayEnd[i])) * Clipper2MMSCale;
        }

        // --- Step 2: batched mid-layer search. Process depth layers in order, dropping each ray out of the
        // active set as soon as it gets its first hit. ---
        var midRayReps = new MidRayRep[rayTagCount];
        var stillActive = new HashSet<long>(Enumerable.Range(1, rayTagCount).Select(i => (long)i));

        // Reused across depth-layer iterations; only the still-active entries are reset each time.
        var midFound = new bool[rayTagCount];
        var midClosestSqr = new double[rayTagCount];
        var midClosestPoint = new Point64[rayTagCount];
        var midReachesContour = new bool[rayTagCount];

        for (int stableIndex = 0; stableIndex < depthLayers.Count && stillActive.Count > 0; stableIndex++)
        {
            var stableLayer = depthLayers[stableIndex].Item2;

            var midRays = new List<(long tag, Point64 origin, Point64 end)>(stillActive.Count);
            foreach (var tag in stillActive)
            {
                midRays.Add((tag, rayOrigin[tag - 1], connectedRayEnd[tag - 1]));
                midFound[tag - 1] = false;
                midReachesContour[tag - 1] = false;
            }

            // Of this ray's output segments, take the one whose start is nearest the origin.
            // The mid ray is already clipped to end at the top layer exit, so a segment touching that exit
            // point means the depth region runs out to the contour rather than stopping short of it.
            StreamChunkedIntersections(stableLayer, midRays, ChunkSizeShortRays, (tag, path) =>
            {
                int ix = (int)(tag - 1);
                double dSqr = Clipper.DistanceSqr(path[0], rayOrigin[ix]);
                if (!midFound[ix] || dSqr < midClosestSqr[ix])
                {
                    midFound[ix] = true;
                    midClosestSqr[ix] = dSqr;
                    midClosestPoint[ix] = path[0];
                }

                if (Clipper.DistanceSqr(path[1], connectedRayEnd[ix]) < ConnectedEndpointToleranceSqr ||
                    Clipper.DistanceSqr(path[0], connectedRayEnd[ix]) < ConnectedEndpointToleranceSqr)
                {
                    midReachesContour[ix] = true;
                }
            });

            var resolvedThisLayer = new List<long>();
            foreach (var tag in stillActive)
            {
                int ix = (int)(tag - 1);
                if (!midFound[ix])
                    continue; // nothing at this depth yet - keep searching deeper layers

                double closestMidIntersection = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[ix], midClosestPoint[ix])) * Clipper2MMSCale;
                bool foundConnectedMid = closestMidIntersection < firstContourIntersection[ix];

                int r = (int)(ix % rayCount);
                double angle = r * angleStep;

                midRayReps[ix] = foundConnectedMid
                    ? new MidRayRep(angle, firstContourIntersection[ix], depthLayers[stableIndex].Item1, closestMidIntersection, midReachesContour[ix])
                    : new MidRayRep(angle, firstContourIntersection[ix], 0, closestMidIntersection);

                resolvedThisLayer.Add(tag);
            }

            foreach (var tag in resolvedThisLayer)
                stillActive.Remove(tag);
        }

        // --- Step 3: assemble one RankedRayCastResult per analysis point ---
        for (int p = 0; p < pointCount; p++)
        {
            var rays = new List<MidRayRep>();
            for (int r = 0; r < rayCount; r++)
            {
                var rep = midRayReps[p * rayCount + r];
                if (rep != null)
                    rays.Add(rep);
            }

            if (rays.Count == 0)
            {
                results.Add(new RankedRayCastResult(rays, analysisPoints[p], 1));
            }
            else
            {
                double maxDepth = rays.Max(c => c.MaxDepth);
                results.Add(new RankedRayCastResult(rays, analysisPoints[p], maxDepth));
            }
        }

        return results;
    }

    // Propagates the ray-tag id (stored in Z on the open-subject endpoints) onto any new intersection point.
    // Clip-side edges (contour / stable-layer paths) always keep Z == 0, since we never tag them, so exactly
    // one side of every open-vs-closed intersection carries the real tag.
    private void PropagateOpenSubjectZ(Point64 bot1, Point64 top1, Point64 bot2, Point64 top2, ref Point64 intersectPt)
    {
        if (bot1.Z != 0) intersectPt.Z = bot1.Z;
        else if (top1.Z != 0) intersectPt.Z = top1.Z;
        else if (bot2.Z != 0) intersectPt.Z = bot2.Z;
        else intersectPt.Z = top2.Z;
    }


    private Point64 RotateNormal(Point64 originalDirection, double angleRad)
    {
        double cosa = Math.Cos(angleRad);
        double sina = Math.Sin(angleRad);
        return new Point64(originalDirection.X * cosa - originalDirection.Y * sina, originalDirection.Y * cosa + originalDirection.X * sina);
    }

    private bool IsPointOutsideContour(Point64 point, Paths64 paths)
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


    /// <summary>
    /// Same as FactorizeRankedRayCastResut(RankedRayCastResult, ...), but for a batch of ranked results.
    /// depthLayers replaces the single maxRankContour parameter: each result's own maxRankContour is derived
    /// from its StableDepth exactly the way the call site used to do it -
    /// depthLayers.First(t => t.Item1 <= result.StableDepth).Item2 - so results sharing the same StableDepth
    /// resolve to the same contour and get cast together. Results with different StableDepth values are
    /// genuinely being clipped against different regions, so they can't be combined for that part of the work
    /// (per your note).
    ///
    /// Two batching opportunities are exploited, each via one Clipper64.Execute call instead of many:
    ///  - "center" ray-fan: cast against the same layerRegion for every result, and - looking at the original
    ///    per-ray loop - it doesn't actually depend on which ray you're on (only factorizeShrinkage's use of
    ///    the ray's Orientation does). The original recomputed it once per ray anyway; here it's computed once
    ///    per result and all results' center fans are batched into a single Execute, regardless of StableDepth.
    ///  - "mid intersection" ray-fan: one per (result, ray) pair, cast against that result's maxRankContour -
    ///    batched per distinct StableDepth group (one Execute per group, covering every ray of every result in
    ///    that group) instead of one Execute per ray per direction.
    /// Every ray-fan direction is itself tagged via Point64.Z and a ZCallback (same mechanism as
    /// ComputeRankedRaysInAllDirections's list overload), so the flat Clipper output can be split back out
    /// per (result, ray, direction) after the batched Execute.
    /// </summary>
    public List<FactorizedRankedRayCastResult> FactorizeRankedRayCastResut(List<RankedRayCastResult> originalResults,
        LayerRegion layerRegion, List<(double, Paths64)> depthLayers, int rayCount, double maxRayLength, double contourOffset)
    {
        int n = originalResults.Count;
        var results = new List<FactorizedRankedRayCastResult>(n);
        if (n == 0)
            return results;

        double angleStep = Math.PI * 2 / rayCount;
        int clipperUnitLength = (int)Math.Round(1.0 / Clipper2MMSCale); // matches ComputSingleLayerRayCastInAllDirections exactly

        // ---- Part A: "center" ray-fan, one per result (ray-invariant), always cast against layerRegion. ----
        var centerRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();
        for (int i = 0; i < n; i++)
        {
            var origin = originalResults[i].rayCastOrigin;
            for (int d = 0; d < rayCount; d++)
            {
                long tag = i * (long)rayCount + d + 1;
                var dir = RotateNormal(new Point64(clipperUnitLength, 0), d * angleStep);
                var vec = new Point64(dir, maxRayLength);
                var rayEnd = new Point64(origin.X + vec.X, origin.Y + vec.Y);
                centerRays.Add((tag, origin, rayEnd));
            }
        }
        var centerDistances = BatchFirstContourIntersections(layerRegion.ContourAndHoles, centerRays);

        var centerResultPerAnalysis = new SingleLayerRayCastResult[n];
        for (int i = 0; i < n; i++)
        {
            var orientation2Distance = new List<(double, double)>(rayCount);
            for (int d = 0; d < rayCount; d++)
                orientation2Distance.Add((d * angleStep, centerDistances[i * rayCount + d]));
            centerResultPerAnalysis[i] = new SingleLayerRayCastResult(orientation2Distance);
        }

        // ---- Part B: "mid intersection" ray-fan, one per (result, ray), grouped by StableDepth. ----
        // midResultByRequest[i][rIdx] holds the fan for the rIdx-th ray of originalResults[i].
        var midResultByRequest = new SingleLayerRayCastResult[n][];
        for (int i = 0; i < n; i++)
            midResultByRequest[i] = new SingleLayerRayCastResult[originalResults[i].Rays.Count];

        foreach (var group in Enumerable.Range(0, n).ToLookup(i => originalResults[i].StableDepth))
        {
            var maxRankContour = depthLayers.First(t => t.Item1 <= group.Key).Item2;

            // Flatten every (result, ray) pair sharing this StableDepth into one sequential request list.
            var requestOwners = new List<(int resultIndex, int rayIndex)>();
            var midRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();

            foreach (int i in group)
            {
                var rays = originalResults[i].Rays;
                var resultOrigin = originalResults[i].rayCastOrigin;
                for (int rIdx = 0; rIdx < rays.Count; rIdx++)
                {
                    int requestIndex = requestOwners.Count;
                    requestOwners.Add((i, rIdx));

                    var ray = rays[rIdx];
                    var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
                    var midIntersectionPoint = resultOrigin + new Point64(rayDirection, ray.ClosestMaxDepthIntersection + 0.05);

                    for (int d = 0; d < rayCount; d++)
                    {
                        long tag = requestIndex * (long)rayCount + d + 1;
                        var dir = RotateNormal(new Point64(clipperUnitLength, 0), d * angleStep);
                        var vec = new Point64(dir, maxRayLength);
                        var rayEnd = new Point64(midIntersectionPoint.X + vec.X, midIntersectionPoint.Y + vec.Y);
                        midRays.Add((tag, midIntersectionPoint, rayEnd));
                    }
                }
            }

            if (requestOwners.Count == 0)
                continue;
            var midDistances = BatchFirstContourIntersections(maxRankContour, midRays);

            for (int requestIndex = 0; requestIndex < requestOwners.Count; requestIndex++)
            {
                var orientation2Distance = new List<(double, double)>(rayCount);
                for (int d = 0; d < rayCount; d++)
                    orientation2Distance.Add((d * angleStep, midDistances[requestIndex * rayCount + d]));

                var (resultIndex, rayIndex) = requestOwners[requestIndex];
                midResultByRequest[resultIndex][rayIndex] = new SingleLayerRayCastResult(orientation2Distance);
            }
        }

        // ---- Part C: combine, per result and per ray, exactly like the single-result overload's per-ray body. ----
        for (int i = 0; i < n; i++)
        {
            var rays = originalResults[i].Rays;
            var factorizedRays = new List<FactorizedMidRayRep>(rays.Count);

            for (int rIdx = 0; rIdx < rays.Count; rIdx++)
            {
                var ray = rays[rIdx];
                double centerFactor = factorizeShrinkage(ray.Orientation, centerResultPerAnalysis[i]);
                double midIntersectionFactor = factorizeShrinkage(ray.Orientation, midResultByRequest[i][rIdx]);
                factorizedRays.Add(new FactorizedMidRayRep(ray, midIntersectionFactor, centerFactor));
            }

            results.Add(new FactorizedRankedRayCastResult(factorizedRays, originalResults[i].rayCastOrigin, originalResults[i].StableDepth));
        }

        return results;
    }

    // Batches many (origin, rayEnd) 2-point open-subject segments against ONE shared closed clip region,
    // tagging each segment via Point64.Z (see PropagateOpenSubjectZ) so the flat output can be attributed back
    // to individual rays. Computes the same quantity ComputSingleLayerRayCastInAllDirections does per
    // direction, just batched across every (origin, direction) pair instead of one Execute per pair.
    // Returns first-contour-intersection distance in mm per ray, indexed by (tag - 1). Callers use contiguous
    // tags 1..rays.Count. Rays with no segment starting at their origin keep distance 0.
    private double[] BatchFirstContourIntersections(Paths64 clipContour, List<(long tag, Point64 origin, Point64 rayEnd)> rays)
    {
        var distances = new double[rays.Count];
        if (rays.Count == 0)
            return distances;

        var origins = new Point64[rays.Count];
        foreach (var (tag, origin, _) in rays)
            origins[tag - 1] = origin;

        var resolved = new bool[rays.Count];
        StreamChunkedIntersections(clipContour, rays, ChunkSizeLongRays, (tag, path) =>
        {
            int ix = (int)(tag - 1);
            if (resolved[ix]) return;
            var origin = origins[ix];
            if (Clipper.DistanceSqr(path[0], origin) < ConnectedEndpointToleranceSqr)
            {
                distances[ix] = Math.Sqrt(Clipper.DistanceSqr(origin, path[1])) * Clipper2MMSCale;
                resolved[ix] = true;
            }
        });
        return distances;
    }

    // Squared distance (in clipper units) within which an output segment's start counts as "at the ray origin".
    private const double ConnectedEndpointToleranceSqr = 2;

    // Clipper2Z's Execute() scales badly (worse than quadratically, measured) with the number of separate
    // open-subject paths intersected against a single clip region in one call - e.g. ~2us/ray at 100 rays per
    // call but >1800us/ray once a single call carries ~45,000 rays. Capping each Execute call to a chunk keeps
    // every call in the cheap regime while still saving the repeated clip-region setup the original
    // per-ray-per-Execute code paid every time.
    //
    // The two call sites want different base sizes, because the blow-up is driven by how far the subject
    // edges span rather than by ray count alone:
    //  - long rays (the maxRayLength-long contour/fan casts) degrade quickly, so they use small chunks;
    //  - the mid-layer search rays are already truncated to the contour exit point, so they stay cheap and
    //    prefer larger chunks (fewer Execute calls).
    private const int ChunkSizeLongRays = 40;
    private const int ChunkSizeShortRays = 200;

    // ...and the right size also depends on how complex the clip region is, enough that no single value
    // serves both ends. Each Execute pays a fixed cost that scales with the clip (even pre-processed), which
    // favours fewer, larger calls; the superlinear sweep behaviour above favours smaller ones. Measured:
    // on simple contours (tens of vertices) the base sizes are fastest, while on a real depth layer
    // (~7,000 vertices) doubling them was ~14% faster - and applying those doubled sizes to the simple
    // geometry was ~30% SLOWER. So scale with the clip rather than compromise on one value.
    private const int ComplexClipVertexThreshold = 1000;

    private static int ChunkSizeForClip(Paths64 clipContour, int baseChunkSize)
    {
        int vertices = 0;
        foreach (var path in clipContour)
            vertices += path.Count;
        return vertices > ComplexClipVertexThreshold ? baseChunkSize * 2 : baseChunkSize;
    }

    // Streams the chunked open-path solution for `rays` clipped against `clipContour`, invoking `onPath` once
    // per output segment together with the ray tag it came from. Streaming (rather than materialising a
    // per-tag path collection) avoids allocating a Paths64 per ray - at ~17M rays per run that dominated the
    // non-Clipper cost.
    //
    // Parallelism for this workload lives one level up, in ParallelStabilityAnalyser.ProcessAnalysisPoints,
    // which runs whole batched point-groups concurrently. Additionally parallelizing chunks *within* one call
    // (nested under that outer parallelism) was tried and measured slower - thread-pool oversubscription
    // outweighed the extra parallelism - so this stays sequential.
    private void StreamChunkedIntersections(Paths64 clipContour, IReadOnlyList<(long tag, Point64 origin, Point64 end)> rays,
        int baseChunkSize, Action<long, Path64> onPath)
    {
        int chunkSize = ChunkSizeForClip(clipContour, baseChunkSize);

        // Every chunk clips against the same region, and on real parts that region is big - a single depth
        // layer here runs to several thousand vertices, which AddClip would re-digest on every Execute.
        // ReuseableDataContainer64 pre-processes it once and each chunk attaches the prepared data instead.
        // Only worth building when there is more than one chunk to amortise it over.
        ReuseableDataContainer64? preparedClip = null;
        if (rays.Count > chunkSize)
        {
            preparedClip = new ReuseableDataContainer64();
            preparedClip.AddPaths(clipContour, PathType.Clip, false);
        }

        for (int start = 0; start < rays.Count; start += chunkSize)
        {
            int count = Math.Min(chunkSize, rays.Count - start);

            var clipper = new Clipper64();
            clipper.ZCallback = PropagateOpenSubjectZ;
            if (preparedClip != null)
                clipper.AddReuseableData(preparedClip);
            else
                clipper.AddClip(clipContour);

            var subjects = new Paths64(count);
            for (int i = 0; i < count; i++)
            {
                var (tag, origin, end) = rays[start + i];
                subjects.Add(new Path64() { new Point64(origin.X, origin.Y, tag), new Point64(end.X, end.Y, tag) });
            }
            clipper.AddOpenSubject(subjects);

            Paths64 closedSolutionScratch = new Paths64();
            Paths64 openResult = new Paths64();
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolutionScratch, openResult);

            foreach (var path in openResult)
            {
                long tag = 0;
                foreach (var pt in path)
                {
                    if (pt.Z != 0) { tag = pt.Z; break; }
                }
                if (tag != 0)
                    onPath(tag, path);
            }
        }
    }

    private double factorizeShrinkage(double inwardOrientation, SingleLayerRayCastResult rayCasts)
    {


        if (rayCasts.Orientation2ClosesContourIntersection.Count == 0)
            return 0.0; // neutral

        double eps = 1e-12;

        double num = rayCasts.Orientation2ClosesContourIntersection
            .Sum(t => Math.Cos(t.Item1 - inwardOrientation) * t.Item2);

        double den = rayCasts.Orientation2ClosesContourIntersection
            .Sum(t => Math.Abs(Math.Cos(t.Item1 - inwardOrientation) * t.Item2));

        if (den < eps)
            return 0.0; // no directional signal

        return num / den; // in [-1, 1]

    }


}