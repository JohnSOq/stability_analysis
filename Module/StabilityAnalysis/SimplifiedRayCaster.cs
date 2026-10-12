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


    /// <param name="stableProbeDepth">
    /// Depth in mm the fully-stable test aims for. The tracked depth closest to it is used; nothing depends
    /// on hitting it exactly, since the offset below is derived from the depth actually probed.
    /// </param>
    /// <param name="stableAngleDeg">
    /// Wall angle in degrees from horizontal at or above which a point counts as fully stable. 90 accepts
    /// only a vertical or inward-leaning wall, 45 the classic self-supporting limit.
    /// </param>
    public Point64 CheckRankOfPointAndComputeOfsettedAnalysisPoint(Point64 contourPoint, Point64 inwardNormal,
        List<(double, Paths64)> depthLayers, LayerRegion layerRegion, double contourOffset, double stableProbeDepth,
        double stableAngleDeg, out bool fullyStablePoint,out bool structureTooThin)
    {
        Point64 testPoint;

        // Fully stable means the material under this point falls away no steeper than stableAngleDeg. A wall
        // at that angle has receded inwards by depth/tan(angle) once it is depth below the surface, so probe
        // exactly there: if that point still sits on material, the real wall is at least as steep.
        // Deriving the offset from the depth of the entry actually probed is what keeps the criterion
        // independent of the layer height - the same wall passes or fails whether the nearest tracked depth
        // is 0.18 or 0.21mm, because the required offset moves with it. Only a curved wall is sensitive to
        // the probe depth at all, which is why picking the nearest entry rather than interpolating is enough.
        double probeDepth = 0;
        Paths64 probeLayer = null;
        double smallestDeviation = double.MaxValue;
        foreach (var (depth, layer) in depthLayers)
        {
            if (depth <= 0)
                continue; //the top layer itself carries no depth information

            double deviation = Math.Abs(depth - stableProbeDepth);
            if (deviation >= smallestDeviation)
                continue;

            smallestDeviation = deviation;
            probeDepth = depth;
            probeLayer = layer;
        }

        // No tracked depth below the surface: the tracker cannot answer the question, so send the point to
        // the full analysis rather than declaring it stable on no evidence.
        if (probeLayer != null)
        {
            double stableOffset = probeDepth / Math.Tan(stableAngleDeg * Math.PI / 180.0);
            testPoint = contourPoint + new Point64(inwardNormal, stableOffset);
            if (!IsPointOutsideContour(testPoint, probeLayer))
            {
                fullyStablePoint = true;
                structureTooThin = false;
                return contourPoint;
            }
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
         double maxRayLengths, int rayCount, List<(double depth, Paths64 slice)> rawSlices = null, double connectivityLayerDistanceMm = 0)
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
        double reachesContourToleranceSqr = Math.Pow(DepthRegionReachesContourToleranceMm / Clipper2MMSCale, 2);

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

                if (Clipper.DistanceSqr(path[1], connectedRayEnd[ix]) < reachesContourToleranceSqr ||
                    Clipper.DistanceSqr(path[0], connectedRayEnd[ix]) < reachesContourToleranceSqr)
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
        var pointMaxDepth = new double[pointCount];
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
                pointMaxDepth[p] = 1;
                results.Add(new RankedRayCastResult(rays, analysisPoints[p], 1));
            }
            else
            {
                double maxDepth = rays.Max(c => c.MaxDepth);
                pointMaxDepth[p] = maxDepth;
                results.Add(new RankedRayCastResult(rays, analysisPoints[p], maxDepth));
            }
        }

        // --- Step 4: for rays that stopped short of their point's deepest anchor, decide whether they are
        // nonetheless anchored, by walking down the slice stack. ---
        ResolveAnchoringByDescent(midRayReps, rayOrigin, pointMaxDepth, rawSlices, rayCount, maxRayLengths, angleStep, connectivityLayerDistanceMm);

        return results;
    }

    /// <summary>
    /// A ray that only reached a shallow depth can still be properly anchored: on a tilted wall the material
    /// continues downwards and outwards, just not within the current contour. The depth bucket cannot show
    /// this because every entry is intersected with the current layer, so this works on the un-intersected
    /// slices instead.
    ///
    /// Starting from the stretch of the ray that lies inside the slice at the depth the ray reached, step one
    /// layer deeper at a time and extend that stretch only through segments that actually overlap it. If the
    /// stretch ever extends as far as where the ray enters the slice at the point's deepest anchor, there is
    /// a continuous run of material from the ray out to that anchor and the ray counts as anchored. If the
    /// overlap breaks first, the material ends - a floating shelf - and it does not.
    ///
    /// Only rays that reached the contour at a depth below their point's maximum are candidates, which on
    /// real geometry is a small percentage, so the walk is cheap despite being iterative.
    /// </summary>
    private void ResolveAnchoringByDescent(MidRayRep[] midRayReps, Point64[] rayOrigin, double[] pointMaxDepth,
        List<(double depth, Paths64 slice)> rawSlices, int rayCount, double maxRayLengths, double angleStep,
        double connectivityLayerDistanceMm)
    {
        if (rawSlices == null || rawSlices.Count == 0)
            return;

        var candidates = new List<int>();
        for (int ix = 0; ix < midRayReps.Length; ix++)
        {
            var rep = midRayReps[ix];
            if (rep == null || !rep.MaxDepthReachesContour)
                continue;
            if (rep.MaxDepth <= 0 || rep.MaxDepth >= pointMaxDepth[ix / rayCount])
                continue; // no depth reached, or already at the point's deepest anchor
            candidates.Add(ix);
        }
        if (candidates.Count == 0)
            return;

        // Full-length rays: the anchoring material is outside the current contour, so the rays truncated at
        // the contour exit in step 1 would never reach it.
        Point64 FullRayEnd(int ix)
        {
            var direction = RotateNormal(new Point64(MM2ClipperScale, 0), (ix % rayCount) * angleStep);
            var vector = new Point64(direction, maxRayLengths);
            return new Point64(rayOrigin[ix].X + vector.X, rayOrigin[ix].Y + vector.Y);
        }

        // The slice each candidate has to get down to: the one at its own point's deepest anchor. Reaching it
        // is decided by the walk below and nothing else. An earlier version instead measured, on that slice
        // alone, how far along the ray the deep material starts, and called the ray anchored as soon as its
        // reach passed that distance. That is not a connectivity test: wherever the analysis point happened to
        // sit above deep material - an overhang over a base, the very case this is meant to reject - the
        // distance came out as zero and every candidate was anchored before the walk had taken a single step.
        var targetSliceIndex = new int[midRayReps.Length];
        var targetSlices = new HashSet<int>();
        foreach (var group in candidates.ToLookup(ix => pointMaxDepth[ix / rayCount]))
        {
            int si = SliceIndexNearestDepth(rawSlices, group.Key);
            targetSlices.Add(si);
            foreach (var ix in group)
                targetSliceIndex[ix] = si;
        }

        // Reach along each ray, seeded from the slice at the depth the ray itself reached.
        var reach = new double[midRayReps.Length];
        var walking = new HashSet<int>();
        foreach (var group in candidates.ToLookup(ix => midRayReps[ix].MaxDepth))
        {
            var startSlice = SliceNearestDepth(rawSlices, group.Key);
            var rays = group.Select(ix => ((long)ix + 1, rayOrigin[ix], FullRayEnd(ix))).ToList();

            StreamChunkedIntersections(startSlice, rays, ChunkSizeLongRays, (tag, path) =>
            {
                int ix = (int)(tag - 1);
                double entry = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[ix], path[0])) * Clipper2MMSCale;
                double exit = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[ix], path[1])) * Clipper2MMSCale;
                // the stretch the ray is actually on: the first segment at or beyond where it entered
                if (entry <= midRayReps[ix].ClosestMaxDepthIntersection + SliceContactToleranceMm && exit > reach[ix])
                    reach[ix] = exit;
            });

            // A candidate reached a depth above its point's deepest anchor, so it can never be anchored here
            // at its own seed depth - it has to earn it by descending.
            foreach (var ix in group)
            {
                if (reach[ix] > 0)
                    walking.Add(ix);
            }
        }

        // Step downwards, extending reach only through overlapping material. The step need not be every
        // layer: connectivityLayerDistanceMm sets how far apart the probed slices are. Coarser is cheaper but
        // can break the contact chain on a steeply tilted thin wall, where consecutive probed slices have
        // shifted sideways further than the wall is thick. The deepest slice is always probed so the target
        // depth is reachable.
        foreach (int s in SliceVisitOrder(rawSlices, connectivityLayerDistanceMm, targetSlices))
        {
            if (walking.Count == 0)
                break;
            var (depth, slice) = rawSlices[s];
            // Slices are ordered deepest first, so a ray is still on its way down while s is at or above its
            // target index. Comparing indices rather than depths means the target slice is hit exactly, even
            // when the probed depths do not land on it.
            var stillWalking = walking.Where(ix => depth > midRayReps[ix].MaxDepth && s >= targetSliceIndex[ix]).ToList();
            if (stillWalking.Count == 0)
                continue;

            var extended = new double[midRayReps.Length];
            var touched = new bool[midRayReps.Length];
            var rays = stillWalking.Select(ix => ((long)ix + 1, rayOrigin[ix], FullRayEnd(ix))).ToList();

            StreamChunkedIntersections(slice, rays, ChunkSizeLongRays, (tag, path) =>
            {
                int ix = (int)(tag - 1);
                double entry = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[ix], path[0])) * Clipper2MMSCale;
                double exit = Math.Sqrt(Clipper.DistanceSqr(rayOrigin[ix], path[1])) * Clipper2MMSCale;
                if (entry > reach[ix] + SliceContactToleranceMm)
                    return; // starts beyond what we can reach, so it is a separate piece of material

                touched[ix] = true;
                if (exit > extended[ix])
                    extended[ix] = exit;
            });

            foreach (var ix in stillWalking)
            {
                // The chain continues as long as something at this depth overlaps it. It does not have to
                // reach further out than before: a wall that leans inwards as it goes down is still one
                // continuous piece of material, and demanding growth at every step would break it.
                if (!touched[ix])
                {
                    walking.Remove(ix); // material ended before connecting - floating shelf
                    continue;
                }
                reach[ix] = extended[ix];
                if (s == targetSliceIndex[ix])
                {
                    midRayReps[ix].AnchoredToGlobalMaxDepth = true;
                    walking.Remove(ix);
                }
            }
        }
    }

    /// <summary>
    /// Lengthens the cantilever of rays that sit on a thin tilted wall carrying on down past the top contour,
    /// by walking that wall down. Fills MidRayRep.TiltedWallLeverLength and TiltedWallDepth; nothing else.
    ///
    /// Such a ray crosses the wall, leaves the top contour after as far as the wall is thick, and has reached
    /// only as deep as that crossing lets it - on a 2mm wall at 30 degrees, 1.15mm at 2mm. Its cantilever then
    /// pivots at the inner face of the wall. The part does not: the wall runs on down and inwards to its base,
    /// and seen from the side it is one solid lever of that whole height. The FE says so too - a 30 degree
    /// hollow cone deflects the same from 2mm to 8mm of wall, while the model, pivoting at the wall, gave the
    /// 2mm one a fifth of the 8mm.
    ///
    /// Candidates are rays whose reached depth region runs out to the top contour and that stopped above the
    /// deepest slice. From the stretch of the ray inside the slice at its own depth, step one slice deeper at
    /// a time through overlapping material - the connectivity rule of ResolveAnchoringByDescent - and note
    /// where along the ray the material at each depth begins. That entry distance is the lever to a pivot at
    /// that depth. The walk stops when the chain breaks, at the deepest slice, or once the entry passes the
    /// ray's cap, where the depth is interpolated to the cap.
    ///
    /// The cap is what keeps this to walls, and it is the ray's own: how far the point's contour carries on in
    /// the ray's direction, measured from the analysis point. A ring's outer contour runs on round to the far
    /// side, so the ray crossing its wall may walk the whole way down; a finger's contour goes no further in
    /// that direction than the finger's own inner face - right where the ray already reached its maximum
    /// depth - so it is not walked at all. A ray whose cap does not pass its original point of maximum depth
    /// is never a candidate: there is no contour out there for a longer lever to belong to.
    /// </summary>
    /// <param name="contourPaths">Per result, the contour path its analysis point was sampled from.</param>
    public void ExtendTiltedWallLevers(List<RankedRayCastResult> results, List<Path64> contourPaths,
        List<(double depth, Paths64 slice)> rawSlices, double maxRayLengths, double connectivityLayerDistanceMm)
    {
        if (rawSlices == null || rawSlices.Count == 0)
            return;

        double deepest = rawSlices[0].depth; // slices are ordered deepest first

        var candidates = new List<(int result, MidRayRep ray)>();
        var caps = new List<double>();
        for (int i = 0; i < results.Count; i++)
        {
            double stableDepth = results[i].StableDepth;
            if (stableDepth >= deepest - SliceContactToleranceMm || contourPaths[i] == null)
                continue; // already anchored as deep as the part goes
            foreach (var ray in results[i].Rays)
            {
                // Only rays that will carry a cantilever, and only those whose depth region runs out to the
                // contour - a ray stopped short by the geometry of the top layer alone is not on a wall.
                if (ray.MaxDepth != stableDepth || !ray.MaxDepthReachesContour || ray.MaxDepth <= 0)
                    continue;
                double cap = Math.Min(ContourReachAlong(contourPaths[i], results[i].rayCastOrigin, ray.Orientation), maxRayLengths);
                if (cap <= Math.Max(ray.ClosestMaxDepthIntersection, ray.LeverLength) + TiltedWallMinExtensionMm)
                    continue; // the contour never carries on past where this ray already reached its depth
                candidates.Add((i, ray));
                caps.Add(cap);
            }
        }
        if (candidates.Count == 0)
            return;

        int n = candidates.Count;
        var origin = new Point64[n];
        var fullEnd = new Point64[n];
        for (int c = 0; c < n; c++)
        {
            var (i, ray) = candidates[c];
            origin[c] = results[i].rayCastOrigin;
            var direction = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
            var vector = new Point64(direction, maxRayLengths);
            fullEnd[c] = new Point64(origin[c].X + vector.X, origin[c].Y + vector.Y);
        }

        double Distance(int c, Point64 p) => Math.Sqrt(Clipper.DistanceSqr(origin[c], p)) * Clipper2MMSCale;

        // Seed: the stretch of the ray inside the slice at its own depth, starting where it entered it.
        var reach = new double[n];
        var entry = new double[n];
        var depthReached = new double[n];
        var walking = new HashSet<int>();
        foreach (var group in Enumerable.Range(0, n).ToLookup(c => candidates[c].ray.MaxDepth))
        {
            var startSlice = SliceNearestDepth(rawSlices, group.Key);
            var rays = group.Select(c => ((long)c + 1, origin[c], fullEnd[c])).ToList();
            var seeded = new bool[n];
            StreamChunkedIntersections(startSlice, rays, ChunkSizeLongRays, (tag, path) =>
            {
                int c = (int)(tag - 1);
                double segmentEntry = Distance(c, path[0]);
                double segmentExit = Distance(c, path[1]);
                if (segmentEntry > candidates[c].ray.ClosestMaxDepthIntersection + SliceContactToleranceMm)
                    return;
                if (!seeded[c] || segmentExit > reach[c])
                {
                    reach[c] = segmentExit;
                    entry[c] = candidates[c].ray.ClosestMaxDepthIntersection;
                    depthReached[c] = candidates[c].ray.MaxDepth;
                    seeded[c] = true;
                }
            });
            foreach (int c in group)
                if (seeded[c])
                    walking.Add(c);
        }

        foreach (int s in SliceVisitOrder(rawSlices, connectivityLayerDistanceMm))
        {
            if (walking.Count == 0)
                break;
            var (depth, slice) = rawSlices[s];
            var stepping = walking.Where(c => depth > depthReached[c] + 1e-9).ToList();
            if (stepping.Count == 0)
                continue;

            var nextReach = new double[n];
            var nextEntry = new double[n];
            var touched = new bool[n];
            var rays = stepping.Select(c => ((long)c + 1, origin[c], fullEnd[c])).ToList();
            StreamChunkedIntersections(slice, rays, ChunkSizeLongRays, (tag, path) =>
            {
                int c = (int)(tag - 1);
                double segmentEntry = Distance(c, path[0]);
                double segmentExit = Distance(c, path[1]);
                if (segmentEntry > reach[c] + SliceContactToleranceMm)
                    return; // beyond what the chain reaches, so a separate piece of material
                if (!touched[c] || segmentEntry < nextEntry[c])
                    nextEntry[c] = segmentEntry;
                if (!touched[c] || segmentExit > nextReach[c])
                    nextReach[c] = segmentExit;
                touched[c] = true;
            });

            foreach (int c in stepping)
            {
                if (!touched[c])
                {
                    walking.Remove(c); // the wall ends here
                    continue;
                }

                double cap = caps[c];
                if (nextEntry[c] > cap)
                {
                    // The pivot would sit further out than the edge supports: stop at the cap, with the depth
                    // the wall has there.
                    double t = (cap - entry[c]) / Math.Max(nextEntry[c] - entry[c], 1e-12);
                    depthReached[c] += Math.Clamp(t, 0.0, 1.0) * (depth - depthReached[c]);
                    entry[c] = cap;
                    walking.Remove(c);
                    continue;
                }

                entry[c] = Math.Max(entry[c], nextEntry[c]);
                reach[c] = nextReach[c];
                depthReached[c] = depth;
            }
        }

        for (int c = 0; c < n; c++)
        {
            var ray = candidates[c].ray;
            // Only a walk that actually carried the pivot further out than the ray's own lever counts. A wall
            // that falls straight down keeps its entry where it was and is left alone.
            if (depthReached[c] > ray.MaxDepth + SliceContactToleranceMm && entry[c] > ray.LeverLength + SliceContactToleranceMm)
            {
                ray.TiltedWallLeverLength = entry[c];
                ray.TiltedWallDepth = depthReached[c];
            }
        }
    }

    /// <summary>
    /// Samples the real depth profile of every cantilever ray at a few intermediate depths and stores it in
    /// MidRayRep.TaperSamples. The cantilever model otherwise joins the tip to the ray's end point with a
    /// straight taper. That is exact on a flat wall at one angle, but a curved underside steepens as it goes
    /// down - under a half dome the radial ray gains depth slowly near the tip and fast further out - and
    /// the straight taper then makes the tip far too thick: 5 to 6 times too stiff for a tip moment at every
    /// dome height measured.
    ///
    /// Every bucket level strictly between the surface and the ray's ramp depth is intersected with the ray,
    /// and the distance at which the ray enters it is a sample - or, given fractions, only the level nearest
    /// each fraction of the ramp depth. The levels are nested, so the
    /// distances grow with depth. Walked rays are sampled the same way: the samples describe the part of
    /// their lever under the top contour, and the walk continues the profile from there - under a half dome
    /// every cantilever ray of a curve-centre point is walked, so skipping them would miss the domes entirely.
    /// </summary>
    public void SampleTaperProfiles(List<RankedRayCastResult> results, List<(double, Paths64)> depthLayers, IReadOnlyList<double>? fractions)
    {
        var requests = new List<(MidRayRep ray, Point64 origin, Point64 end, int layer)>();
        foreach (var result in results)
        {
            double stableDepth = result.StableDepth;
            foreach (var ray in result.Rays)
            {
                // Only rays that will carry a cantilever.
                if (!(ray.MaxDepth == stableDepth || ray.AnchoredToGlobalMaxDepth))
                    continue;
                double rampDepth = Math.Min(ray.RampEndDepth, stableDepth);
                if (rampDepth <= 0 || ray.ClosestMaxDepthIntersection <= 0 || ray.ClosestContourIntersection <= 0)
                    continue;

                var direction = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
                var end = result.rayCastOrigin + new Point64(direction, ray.ClosestContourIntersection);
                if (fractions == null)
                {
                    for (int layer = 0; layer < depthLayers.Count; layer++)
                        if (depthLayers[layer].Item1 > 0 && depthLayers[layer].Item1 < rampDepth - 1e-9)
                            requests.Add((ray, result.rayCastOrigin, end, layer));
                    continue;
                }
                var layersForRay = new HashSet<int>();
                foreach (double fraction in fractions)
                {
                    int layer = LayerIndexNearestDepth(depthLayers, fraction * rampDepth, rampDepth);
                    if (layer >= 0 && layersForRay.Add(layer))
                        requests.Add((ray, result.rayCastOrigin, end, layer));
                }
            }
        }
        if (requests.Count == 0)
            return;

        var samples = new Dictionary<MidRayRep, List<(double, double)>>();
        foreach (var group in Enumerable.Range(0, requests.Count).GroupBy(k => requests[k].layer))
        {
            var members = group.ToList();
            var entry = new double[members.Count];
            var found = new bool[members.Count];
            var rays = members.Select((k, j) => ((long)j + 1, requests[k].origin, requests[k].end)).ToList();
            StreamChunkedIntersections(depthLayers[group.Key].Item2, rays, ChunkSizeShortRays, (tag, path) =>
            {
                int j = (int)(tag - 1);
                double distance = Math.Sqrt(Clipper.DistanceSqr(requests[members[j]].origin, path[0])) * Clipper2MMSCale;
                if (!found[j] || distance < entry[j])
                {
                    entry[j] = distance;
                    found[j] = true;
                }
            });

            double depth = depthLayers[group.Key].Item1;
            for (int j = 0; j < members.Count; j++)
            {
                var ray = requests[members[j]].ray;
                if (!found[j] || entry[j] <= 0 || entry[j] >= ray.ClosestMaxDepthIntersection)
                    continue; // no sample strictly between the tip and where the ray reaches its depth
                if (!samples.TryGetValue(ray, out var list))
                    samples[ray] = list = new List<(double, double)>();
                list.Add((entry[j], depth));
            }
        }

        foreach (var (ray, list) in samples)
            ray.TaperSamples = list.OrderBy(t => t.Item1).ThenByDescending(t => t.Item2).ToArray();
    }

    // The bucket level whose depth is nearest the target, strictly between the surface and rampDepth, or -1.
    internal static int LayerIndexNearestDepth(List<(double, Paths64)> depthLayers, double target, double rampDepth)
    {
        int best = -1;
        double bestDelta = double.MaxValue;
        for (int i = 0; i < depthLayers.Count; i++)
        {
            double depth = depthLayers[i].Item1;
            if (depth <= 0 || depth >= rampDepth - 1e-9)
                continue;
            double delta = Math.Abs(depth - target);
            if (delta < bestDelta)
            {
                bestDelta = delta;
                best = i;
            }
        }
        return best;
    }

    // A ray is only walked when its contour carries on at least this far past where the ray already reached
    // its depth. Below it the difference is the sagitta of a curved face across a narrow feature - 0.07mm
    // across a 6mm finger cut from a 68mm radius - not a wall carrying on.
    internal const double TiltedWallMinExtensionMm = 0.1;

    /// <summary>The path of contourAndHoles that contourPoint lies on, or nearest to.</summary>
    public static Path64 PathContaining(Point64 contourPoint, Paths64 contourAndHoles)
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
    /// How far the contour reaches in a ray's direction, in mm, from the ray's origin: the largest projection
    /// of any of its vertices onto the ray. Straight segments reach no further than their ends, so the
    /// vertices are enough.
    /// </summary>
    private double ContourReachAlong(Path64 contour, Point64 origin, double orientation)
    {
        double cx = Math.Cos(orientation), cy = Math.Sin(orientation);
        double reach = 0;
        foreach (var v in contour)
            reach = Math.Max(reach, (v.X - origin.X) * cx + (v.Y - origin.Y) * cy);
        return reach * Clipper2MMSCale;
    }

    private static double SegmentDistanceSqr(Point64 p, Point64 a, Point64 b)
    {
        double dx = b.X - a.X, dy = b.Y - a.Y;
        double lengthSqr = dx * dx + dy * dy;
        double t = lengthSqr <= 0 ? 0 : Math.Clamp(((p.X - a.X) * dx + (p.Y - a.Y) * dy) / lengthSqr, 0.0, 1.0);
        double ex = p.X - (a.X + t * dx), ey = p.Y - (a.Y + t * dy);
        return ex * ex + ey * ey;
    }

    // Indices of the slices to probe, shallowest first, spaced at least the given distance apart. The deepest
    // slice and every slice in alwaysVisit are included whatever the spacing, so a ray's target depth is
    // never skipped over. A non-positive distance probes every slice.
    private static IEnumerable<int> SliceVisitOrder(List<(double depth, Paths64 slice)> rawSlices, double minSpacingMm,
        ICollection<int> alwaysVisit = null)
    {
        double lastDepth = double.NegativeInfinity;
        for (int s = rawSlices.Count - 1; s >= 0; s--)
        {
            if (s == 0 || minSpacingMm <= 0 || rawSlices[s].depth - lastDepth >= minSpacingMm - 1e-9
                || (alwaysVisit != null && alwaysVisit.Contains(s)))
            {
                lastDepth = rawSlices[s].depth;
                yield return s;
            }
        }
    }

    private static Paths64 SliceNearestDepth(List<(double depth, Paths64 slice)> rawSlices, double depth)
        => rawSlices[SliceIndexNearestDepth(rawSlices, depth)].slice;

    // Slices are ordered deepest first; pick the one closest to the requested depth.
    private static int SliceIndexNearestDepth(List<(double depth, Paths64 slice)> rawSlices, double depth)
    {
        int best = 0;
        double bestDelta = Math.Abs(rawSlices[0].depth - depth);
        for (int i = 1; i < rawSlices.Count; i++)
        {
            double delta = Math.Abs(rawSlices[i].depth - depth);
            if (delta < bestDelta)
            {
                bestDelta = delta;
                best = i;
            }
        }
        return best;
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
    ///  - the mid region and down face ray-fans: one each per (result, ray) pair, cast along that ray against
    ///    the same layerRegion - so this is one Execute for every ray of every result, instead of one per ray
    ///    per direction.
    /// Every ray-fan direction is itself tagged via Point64.Z and a ZCallback (same mechanism as
    /// ComputeRankedRaysInAllDirections's list overload), so the flat Clipper output can be split back out
    /// per (result, ray, direction) after the batched Execute.
    /// </summary>
    /// <param name="contourPoints">Each result's contour point, the free edge its analysis point sits in from - see
    /// FactorizeTipSide.</param>
    public List<FactorizedRankedRayCastResult> FactorizeRankedRayCastResut(List<RankedRayCastResult> originalResults,
        LayerRegion layerRegion, int rayCount, double maxRayLength, double contourOffset, IReadOnlyList<Point64>? contourPoints = null)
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

        // ---- Part B: the overhang and mid region ray-fans, one each per (result, ray), from those parts' middles -
        // see FactorizeTipSide and RegionMiddles. A ray with no mid region casts its mid fan from the overhang's middle
        // and takes no factor from it. One shared clip region means each is a single batch.
        var requestOwners = new List<(int resultIndex, int rayIndex)>();
        var requestSides = new List<(double normal, double midSide)>();
        var midRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();
        var downRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();

        for (int i = 0; i < n; i++)
        {
            var rays = originalResults[i].Rays;
            var resultOrigin = originalResults[i].rayCastOrigin;
            double nearestEdge = double.MaxValue;
            for (int d = 0; d < rayCount; d++)
                nearestEdge = Math.Min(nearestEdge, centerDistances[i * rayCount + d]);

            for (int rIdx = 0; rIdx < rays.Count; rIdx++)
            {
                var ray = rays[rIdx];
                int requestIndex = requestOwners.Count;
                requestOwners.Add((i, rIdx));

                int opposite = ((int)Math.Round(ray.Orientation / angleStep) + rayCount / 2) % rayCount;
                double edgeBehind = Math.Min(centerDistances[i * rayCount + opposite], 2 * nearestEdge);
                var (normal, offset) = InwardNormal(resultOrigin, contourPoints?[i], ray.Orientation, Clipper2MMSCale);
                var (overhang, mid, midSide) = RegionMiddles(ray, normal, offset, edgeBehind);
                requestSides.Add((normal, midSide));

                var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
                var downFaceMiddle = resultOrigin + new Point64(rayDirection, overhang);
                var midRegionMiddle = double.IsNaN(mid) ? downFaceMiddle : resultOrigin + new Point64(rayDirection, mid);

                for (int d = 0; d < rayCount; d++)
                {
                    long tag = requestIndex * (long)rayCount + d + 1;
                    var dir = RotateNormal(new Point64(clipperUnitLength, 0), d * angleStep);
                    var vec = new Point64(dir, maxRayLength);
                    midRays.Add((tag, midRegionMiddle, new Point64(midRegionMiddle.X + vec.X, midRegionMiddle.Y + vec.Y)));
                    downRays.Add((tag, downFaceMiddle, new Point64(downFaceMiddle.X + vec.X, downFaceMiddle.Y + vec.Y)));
                }
            }
        }

        var downFactorByRequest = new double[requestOwners.Count];
        var midFactorByRequest = new double[requestOwners.Count];
        if (requestOwners.Count > 0)
        {
            var downDistances = BatchFirstContourIntersections(layerRegion.ContourAndHoles, downRays);
            var midDistances = BatchFirstContourIntersections(layerRegion.ContourAndHoles, midRays);
            for (int requestIndex = 0; requestIndex < requestOwners.Count; requestIndex++)
            {
                var (normal, midSide) = requestSides[requestIndex];
                IEnumerable<(double, double)> Fan(double[] distances) =>
                    Enumerable.Range(0, rayCount).Select(d => (d * angleStep, distances[requestIndex * rayCount + d]));
                downFactorByRequest[requestIndex] = FactorizeTipSide(Fan(downDistances), normal);
                midFactorByRequest[requestIndex] = double.IsNaN(midSide) ? 1.0 : FactorizeTipSide(Fan(midDistances), normal, midSide);
            }
        }

        // ---- Part C: combine, per result and per ray. ----
        int request = 0;
        for (int i = 0; i < n; i++)
        {
            var rays = originalResults[i].Rays;
            var factorizedRays = new List<FactorizedMidRayRep>(rays.Count);

            for (int rIdx = 0; rIdx < rays.Count; rIdx++)
            {
                var ray = rays[rIdx];
                double centerFactor = factorizeShrinkage(ray.Orientation, centerResultPerAnalysis[i]);
                factorizedRays.Add(new FactorizedMidRayRep(ray, midFactorByRequest[request], centerFactor, downFactorByRequest[request]));
                request++;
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

    // How close two stretches along a ray have to be to count as touching, in mm. Slice boundaries at
    // consecutive depths meet exactly only in exact arithmetic, so contact needs a little slack.
    internal const double SliceContactToleranceMm = 0.01;

    // Squared distance (in clipper units) within which an output segment's start counts as "at the ray origin".
    private const double ConnectedEndpointToleranceSqr = 2;

    // How close the reached-depth region has to get to the top layer contour to count as running out to it.
    // Deliberately NOT ConnectedEndpointToleranceSqr: that one matches a segment start against the ray
    // origin, an exact coincidence, whereas this compares two independently computed polygon boundaries.
    // On a tilted wall the depth region recedes slightly with depth, so the two run together but miss by
    // microns - measured over a layer, gaps cluster below ~5um or above ~100um with almost nothing in
    // between, and this sits in that empty band.
    private const double DepthRegionReachesContourToleranceMm = 0.01;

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

    /// <summary>
    /// The share a cantilever keeps of what a part of the top layer drives, from the material around that part's
    /// middle. Along each ray the top layer has two parts: the overhang, from the free edge to where the cantilever
    /// ends, and the mid region beyond, on to the contour; across the layer the line through the cantilever's end,
    /// parallel to the edge, splits the two. A cantilever walked down a wall ends at the contour or past it, and then
    /// the whole region is overhang. From the middle of either part - see RegionMiddles - a fan runs to the region's
    /// contour, and each reach is weighed along the inward normal: towards the anchor into A, towards the tip into T.
    /// The mid region's fan stops at the split on its tip side, where the overhang begins. The overhang's runs on past
    /// the split on its anchor side, into the mid region: all of that holds the overhang down. Stopped at the split, a
    /// ring round a hole had nothing on its anchor side but the split's straight line, while its tip side wraps round
    /// the hole, and the half cones' overhangs standing on the plate kept 0.73 of their shrinkage where the FE has them
    /// at their 2D sections' level.
    ///
    /// Where A holds at least as much the cantilever keeps all of it. On any straight extrusion - a finger, a knee, a
    /// wall - the tip side mirrors the overhang's own anchor side across a line parallel to the edge and the mid
    /// region's two sides mirror each other, so A >= T for every ray, oblique ones too, and nothing changes. Around a
    /// dome the ring wraps round the tip's side instead, the material there shrinking with the overhang pulls it
    /// inwards, and the cantilever keeps 2A / (A + T).
    ///
    /// Taken twice per ray: around the middle of the overhang, for the shrinkage moment
    /// (FactorizedMidRayRep.FactorizationDownMiddle), and around the middle of the mid region, for the anchor's motion
    /// that region drives (FactorizedMidRayRep.FactorizationAtMid).
    /// </summary>
    /// <param name="fan">Direction and reach in mm to the region's contour, from the part's middle; all 0 where the
    /// middle lies outside the region.</param>
    /// <param name="normal">The inward normal's direction: from the free edge into the part.</param>
    /// <param name="splitBehind">How far behind the middle, along the normal towards the tip, the fan stops: the
    /// mid region's distance from the split; nowhere for the overhang's fan.</param>
    internal static double FactorizeTipSide(IEnumerable<(double direction, double reach)> fan, double normal,
        double splitBehind = double.PositiveInfinity)
    {
        double towardsAnchor = 0, towardsTip = 0;
        foreach (var (direction, reach) in fan)
        {
            double along = Math.Cos(direction - normal), r = reach;
            if (along < 0)
                r = Math.Min(r, splitBehind / -along);
            double c = along * r;
            if (c > 0) towardsAnchor += c; else towardsTip -= c;
        }
        return towardsTip <= towardsAnchor ? 1.0 : 2 * towardsAnchor / (towardsAnchor + towardsTip);
    }

    /// <summary>
    /// Where the middles of the ray's two parts of the top layer lie along the ray from the analysis point, in mm - see
    /// FactorizeTipSide - with the mid region's distance from the split along the normal. The overhang's middle is
    /// halfway between the edge and the split across the layer: the edge lies offset / cos back along a ray at that
    /// angle to the normal, which is exact on a straight edge, where the lever's own edgeBehind is held short for rays
    /// running near it. Mid is NaN where the ray has no mid region.
    /// </summary>
    internal static (double overhang, double mid, double midSide) RegionMiddles(MidRayRep ray, double normal,
        double offset, double edgeBehind)
    {
        double end = ray.SurfaceLeverLength;
        double cos = Math.Cos(ray.Orientation - normal);
        double behind = cos > MinNormalCosine ? offset / cos : edgeBehind;
        double overhang = 0.5 * (end - behind);
        if (!(end < ray.ClosestContourIntersection - SplitToleranceMm))
            return (overhang, double.NaN, double.NaN);
        double mid = 0.5 * (end + ray.ClosestContourIntersection);
        return (overhang, mid, (mid - end) * cos);
    }

    /// <summary>The inward normal's direction and the analysis point's offset in mm, from the contour point; the ray's own
    /// direction and no offset where there is no contour point.</summary>
    internal static (double normal, double offset) InwardNormal(Point64 origin, Point64? contourPoint, double orientation, double mmPerUnit)
    {
        if (contourPoint is not { } c || (c.X == origin.X && c.Y == origin.Y))
            return (orientation, 0.0);
        return (Math.Atan2(origin.Y - c.Y, origin.X - c.X), Math.Sqrt(Clipper.DistanceSqr(origin, c)) * mmPerUnit);
    }

    // A ray at least this far off the edge's tangent finds the edge offset / cos behind its analysis point.
    private const double MinNormalCosine = 1e-3;

    // A cantilever ending this close to the contour leaves no mid region.
    private const double SplitToleranceMm = 1e-5;

    internal static double factorizeShrinkage(double inwardOrientation, SingleLayerRayCastResult rayCasts)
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