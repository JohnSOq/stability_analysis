using Clipper2ZLib;
using Microsoft.VisualBasic;

namespace StabilityAnalysis;

public class PolygonRayCaster
{
    private readonly double Clipper2MMSCale;
    private readonly double MM2ClipperScale;

    public PolygonRayCaster(double clipper2MmsCale)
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
        List<(double, Paths64)> depthLadder, LayerRegion layerRegion, double contourOffset, double stableProbeDepth,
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
        foreach (var (depth, layer) in depthLadder)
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
    /// Casts a fan of rays from every analysis point. depthLadder and layerRegion are shared by all points;
    /// only the ray-cast origin varies per entry. The result at index i corresponds to analysisPoints[i].
    ///
    /// Every (point, direction) ray is batched into a handful of Clipper64.Execute calls:
    ///  - one Execute for the top-layer-contour intersection, across ALL points and ALL rays at once;
    ///  - one Execute per depth layer for the "find the nearest mid layer" search, across only the rays that
    ///    are still unresolved at that depth, so each ray drops out once it gets its first hit.
    /// Total Execute calls is O(depthLadder.Count), independent of how many points/rays are being cast,
    /// instead of O(pointCount * rayCount * depthLadder.Count) for a ray-at-a-time implementation.
    ///
    /// To recover which output segment belongs to which (point, ray) pair after batching, every ray's
    /// endpoints are tagged with a unique id in Point64.Z (requires the Clipper2Z/USINGZ build), and a
    /// ZCallback propagates that id onto any newly created intersection point.
    /// </summary>
    public List<PointRays> CastRays(List<Point64> analysisPoints, List<(double, Paths64)> depthLadder, LayerRegion layerRegion,
         double maxRayLengths, int rayCount)
    {
        int pointCount = analysisPoints.Count;
        var results = new List<PointRays>(pointCount);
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
        var midRayReps = new Ray[rayTagCount];
        var stillActive = new HashSet<long>(Enumerable.Range(1, rayTagCount).Select(i => (long)i));
        double reachesContourToleranceSqr = Math.Pow(DepthRegionReachesContourToleranceMm / Clipper2MMSCale, 2);

        // Reused across depth-layer iterations; only the still-active entries are reset each time.
        var midFound = new bool[rayTagCount];
        var midClosestSqr = new double[rayTagCount];
        var midClosestPoint = new Point64[rayTagCount];
        var midReachesContour = new bool[rayTagCount];

        for (int stableIndex = 0; stableIndex < depthLadder.Count && stillActive.Count > 0; stableIndex++)
        {
            var stableLayer = depthLadder[stableIndex].Item2;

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
                    ? new Ray(angle, firstContourIntersection[ix], depthLadder[stableIndex].Item1, closestMidIntersection, midReachesContour[ix])
                    : new Ray(angle, firstContourIntersection[ix], 0, closestMidIntersection);

                resolvedThisLayer.Add(tag);
            }

            foreach (var tag in resolvedThisLayer)
                stillActive.Remove(tag);
        }

        // --- Step 3: assemble one PointRays per analysis point ---
        for (int p = 0; p < pointCount; p++)
        {
            var rays = new List<Ray>();
            for (int r = 0; r < rayCount; r++)
            {
                var rep = midRayReps[p * rayCount + r];
                if (rep != null)
                    rays.Add(rep);
            }

            results.Add(new PointRays(rays, analysisPoints[p], rays.Count == 0 ? 1 : rays.Max(c => c.MaxDepth)));
        }

        return results;
    }

    /// <summary>
    /// Lengthens the cantilever of rays that sit on a thin tilted wall carrying on down past the top contour,
    /// by walking that wall down. Fills Ray.WalkLength and WalkDepth; nothing else.
    ///
    /// Such a ray crosses the wall, leaves the top contour after as far as the wall is thick, and has reached
    /// only as deep as that crossing lets it - on a 2mm wall at 30 degrees, 1.15mm at 2mm. Its cantilever then
    /// pivots at the inner face of the wall. The part does not: the wall runs on down and inwards to its base,
    /// and seen from the side it is one solid lever of that whole height. The FE says so too - a 30 degree
    /// hollow cone deflects the same from 2mm to 8mm of wall, while the model, pivoting at the wall, gave the
    /// 2mm one a fifth of the 8mm.
    ///
    /// Candidates are all rays whose reached depth region runs out to the top contour and that stopped above
    /// the deepest level of the depth ladder - as deep as the part goes within the probe window. From the
    /// stretch of the ray inside the slice at its own depth, step one slice deeper at a time through
    /// overlapping material - material starting beyond the stretch reached so far is a separate piece, a
    /// floating shelf, and does not continue the chain - and note where along the ray the material at each
    /// depth begins. That entry distance is the lever to a pivot at that depth. The walk stops when the chain
    /// breaks or at the deepest slice. How deep it got is the ray's ReachedDepth, which picks the spider; where
    /// along the ray it reached each depth is its WalkProfile.
    ///
    /// Only material touching the stretch the walk stands on carries it on: a separate piece further back along the
    /// ray - another plate under the point, with powder between - is not where the wall goes. Where the slice holds
    /// the walk's position the wall drops straight down there, whatever joins it from the side - a lower finger
    /// growing out of the stem the walk is going down; where it does not, the wall leans out to where the slice's
    /// material begins further along. The walk is unidirectional: it ends where neither holds, the wall having turned
    /// back towards the free edge - a bend; an anchor path completes it from there. The contour bound does not stop the walk: where the ray, from the
    /// analysis point, leaves the convex hull of the point's contour - see HullExitAlong. A ring's hull is its whole
    /// disc, so the ray crossing its wall walks down inside its contour bound; a finger's hull goes no further in that
    /// direction than the finger's own inner face, so a finger's walk runs on under powder past it.
    /// Only the top layer shrinks, so the cantilever's curling part ends where the walk exceeds the contour bound,
    /// but not before the ray's exit - see WalkTrace.Finish. The cap node marks that end, Ray.CapDistance.
    /// </summary>
    /// <param name="contourPaths">Per result, the contour path its analysis point was sampled from.</param>
    /// <param name="levelDepths">The depth ladder's levels, deepest first, which ReachedDepth is read on.</param>
    public void WalkDownTiltedWalls(List<PointRays> results, List<Path64> contourPaths,
        List<(double depth, Paths64 slice)> rawSlices, IReadOnlyList<double> levelDepths, double maxRayLengths,
        double connectivityLayerDistanceMm)
    {
        if (rawSlices == null || rawSlices.Count == 0 || levelDepths.Count == 0)
            return;

        double deepestLevel = levelDepths[0]; // both are ordered deepest first

        var candidates = new List<(int result, Ray ray)>();
        var contourBounds = new List<double>();
        var contourBound = ContourBounds(results, contourPaths, Clipper2MMSCale);
        for (int i = 0; i < results.Count; i++)
        {
            if (contourPaths[i] == null)
                continue;
            foreach (var ray in results[i].Rays)
            {
                // Only rays whose depth region runs out to the contour - a ray stopped short by the geometry
                // of the top layer alone is not on a wall - and that are not already as deep as the part goes.
                if (!ray.MaxDepthReachesExit || ray.MaxDepth <= 0 || ray.MaxDepth >= deepestLevel - SliceContactToleranceMm)
                    continue;
                candidates.Add((i, ray));
                contourBounds.Add(Math.Min(contourBound(i, ray.Orientation), maxRayLengths));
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
            origin[c] = results[i].AnalysisPoint;
            var direction = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
            var vector = new Point64(direction, maxRayLengths);
            fullEnd[c] = new Point64(origin[c].X + vector.X, origin[c].Y + vector.Y);
        }

        double Distance(int c, Point64 p) => Math.Sqrt(Clipper.DistanceSqr(origin[c], p)) * Clipper2MMSCale;

        // Seed: the stretch of the ray inside the slice at its own depth, starting where it entered it.
        var reach = new double[n];
        var trace = new WalkTrace[n];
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
                if (segmentEntry > candidates[c].ray.AnchorDistance + SliceContactToleranceMm)
                    return;
                if (!seeded[c] || segmentExit > reach[c])
                {
                    reach[c] = segmentExit;
                    seeded[c] = true;
                }
            });
            foreach (int c in group)
                if (seeded[c])
                {
                    trace[c] = new WalkTrace(candidates[c].ray.AnchorDistance, candidates[c].ray.MaxDepth);
                    walking.Add(c);
                }
        }

        foreach (int s in SliceVisitOrder(rawSlices, connectivityLayerDistanceMm))
        {
            if (walking.Count == 0)
                break;
            var (depth, slice) = rawSlices[s];
            var stepping = walking.Where(c => depth > trace[c].Depth + 1e-9).ToList();
            if (stepping.Count == 0)
                continue;

            var nextReach = new double[n];
            var nextEntry = new double[n];
            var touched = new bool[n];
            var holdsPosition = new bool[n];
            var rays = stepping.Select(c => ((long)c + 1, origin[c], fullEnd[c])).ToList();
            StreamChunkedIntersections(slice, rays, ChunkSizeLongRays, (tag, path) =>
            {
                int c = (int)(tag - 1);
                double segmentEntry = Distance(c, path[0]);
                double segmentExit = Distance(c, path[1]);
                double position = trace[c].Entry;
                if (segmentEntry > reach[c] + SliceContactToleranceMm || segmentExit < position - SliceContactToleranceMm)
                    return; // not touching the stretch the walk stands on, so a separate piece of material
                if (segmentEntry <= position + SliceContactToleranceMm)
                    holdsPosition[c] = true;
                else if (!touched[c] || segmentEntry < nextEntry[c])
                    nextEntry[c] = segmentEntry;
                if (!touched[c] || segmentExit > nextReach[c])
                    nextReach[c] = segmentExit;
                touched[c] = true;
            });

            foreach (int c in stepping)
            {
                if (holdsPosition[c])
                    nextEntry[c] = trace[c].Entry; // the wall drops straight down
                if (!touched[c] || !trace[c].Step(nextEntry[c], depth))
                {
                    walking.Remove(c); // the wall ends here, or turns back
                    continue;
                }
                reach[c] = nextReach[c];
            }
        }

        for (int c = 0; c < n; c++)
            trace[c]?.Finish(candidates[c].ray, contourBounds[c], levelDepths, connectivityLayerDistanceMm);
    }

    /// <summary>
    /// One ray's walk down a wall, recorded the same way by both casters: the pivot so far - where along the
    /// ray the material at the depth reached begins - and every depth on the way, as the walk's depth profile.
    /// </summary>
    internal sealed class WalkTrace
    {
        private readonly List<(double Distance, double Depth)> _points = new();

        /// <summary>Where along the ray the walk stands: the pivot so far, the walked cantilever's length.</summary>
        public double Entry { get; private set; }
        public double Depth { get; private set; }

        /// <summary>
        /// Whether the walk stopped at a bend: a slice whose material, connected to the stretch the walk stands on,
        /// begins nearer to the free edge than the pivot so far - the wall turning back. A wall dropping straight
        /// down is no bend - a cone-like part may run at constant diameter for a while.
        /// </summary>
        public bool Bent { get; private set; }

        /// <param name="entry">Where along the ray it reached its MaxDepth: the walk starts from there.</param>
        public WalkTrace(double entry, double depth)
        {
            Entry = entry;
            Depth = depth;
            _points.Add((entry, depth));
        }

        /// <summary>
        /// One slice deeper, whose connected material begins nextEntry along the ray; false, and the walk ends, where
        /// that is nearer than the pivot so far - the bend. Where the pivot does not move the wall drops straight
        /// down there, which the profile keeps as a step: the depth on arriving and the deepest it drops to, at the
        /// same distance.
        /// </summary>
        public bool Step(double nextEntry, double depth)
        {
            if (nextEntry < Entry - SliceContactToleranceMm)
            {
                Bent = true;
                return false;
            }
            Entry = Math.Max(Entry, nextEntry);
            Depth = depth;
            var last = _points[^1];
            if (Entry > last.Distance + SliceContactToleranceMm)
                _points.Add((Entry, depth));
            else if (_points.Count >= 2 && _points[^2].Distance >= last.Distance - SliceContactToleranceMm)
                _points[^1] = (last.Distance, depth); // further down the same drop
            else
                _points.Add((last.Distance, depth));
            return true;
        }

        /// <summary>
        /// Writes the walk onto the ray: how deep it reached, read on the depth ladder; where it carried the pivot
        /// out past the ray's own lever, the walked cantilever with its depth profile; and the cap node, where the
        /// curling part ends: where the walk exceeds the contour bound, but not before the ray's exit -
        /// max(min(walk length, contour bound), exit), the walk length 0 where it carried the pivot no further.
        /// A switched ray keeps that cap node.
        /// </summary>
        /// <param name="contourBound">How far the point's contour reaches in the ray's direction.</param>
        /// <param name="depthStep">How far apart the walk probed its slices; the profile is kept to that.</param>
        public void Finish(Ray ray, double contourBound, IReadOnlyList<double> levelDepths, double depthStep)
        {
            ray.ReachedDepth = Math.Max(ray.MaxDepth, LevelAtOrAbove(levelDepths, Depth));
            (ray.WalkEndDistance, ray.WalkEndDepth) = (Entry, Depth);
            // Only a walk that actually carried the pivot further out than the ray's own lever lengthens the
            // cantilever. A wall that falls straight down keeps its entry where it was and is left alone.
            bool lengthens = Depth > ray.MaxDepth + SliceContactToleranceMm && Entry > ray.CappedAnchorDistance + SliceContactToleranceMm;
            ray.CapDistance = Math.Max(Math.Min(lengthens ? Entry : 0, contourBound), ray.ExitDistance);
            if (!lengthens)
                return;
            ray.WalkLength = Entry;
            ray.WalkDepth = Depth;
            var kept = Simplify(_points, depthStep);
            ray.WalkProfile = kept.Skip(1).ToArray(); // without the start, which the cantilever has as its anchor
        }

        // The deepest ladder level no deeper than depth.
        private static double LevelAtOrAbove(IReadOnlyList<double> levelDepths, double depth)
        {
            foreach (double level in levelDepths)
                if (level <= depth + SliceContactToleranceMm)
                    return level;
            return 0;
        }

        // Douglas-Peucker on depth: drops the points that lie within one probed step of the straight line through
        // the ones kept, which the walk could not tell from that line anyway. A straight wall comes down to its
        // two ends, a wall that stays thin and then drops into a stem to its bend and the drop.
        private static List<(double Distance, double Depth)> Simplify(List<(double Distance, double Depth)> points, double tolerance)
        {
            var keep = new bool[points.Count];
            keep[0] = keep[^1] = true;
            var stack = new Stack<(int, int)>();
            stack.Push((0, points.Count - 1));
            while (stack.Count > 0)
            {
                var (a, b) = stack.Pop();
                if (b - a < 2)
                    continue;
                var (s0, d0) = points[a];
                var (s1, d1) = points[b];
                int worst = -1;
                double worstOff = tolerance;
                for (int k = a + 1; k < b; k++)
                {
                    // the points between two at one distance are on that drop
                    double line = s1 > s0 ? d0 + (d1 - d0) * (points[k].Distance - s0) / (s1 - s0) : points[k].Depth;
                    double off = Math.Abs(points[k].Depth - line);
                    if (off > worstOff)
                    {
                        worstOff = off;
                        worst = k;
                    }
                }
                if (worst < 0)
                    continue;
                keep[worst] = true;
                stack.Push((a, worst));
                stack.Push((worst, b));
            }
            return points.Where((_, k) => keep[k]).ToList();
        }
    }

    /// <summary>
    /// Samples the real depth profile of every ray it is given - the spider's - at a few intermediate depths
    /// and stores it in Ray.DepthProfile. The cantilever model otherwise joins the tip to the ray's end point with a
    /// straight taper. That is exact on a flat wall at one angle, but a curved underside steepens as it goes
    /// down - under a half dome the radial ray gains depth slowly near the tip and fast further out - and
    /// the straight taper then makes the tip far too thick: 5 to 6 times too stiff for a tip moment at every
    /// dome height measured.
    ///
    /// Every ladder level strictly between the surface and the ray's ramp depth is intersected with the ray,
    /// and the distance at which the ray enters it is a sample - or, given fractions, only the level nearest
    /// each fraction of the ramp depth. The levels are nested, so the
    /// distances grow with depth. Walked rays are sampled the same way: the samples describe the part of
    /// their lever under the top contour, and the walk continues the profile from there - under a half dome
    /// every cantilever ray of a curve-centre point is walked, so skipping them would miss the domes entirely.
    /// </summary>
    public void SampleDepthProfiles(List<PointRays> results, List<(double, Paths64)> depthLadder, IReadOnlyList<double>? fractions)
    {
        var requests = new List<(Ray ray, Point64 origin, Point64 end, int layer)>();
        foreach (var result in results)
        {
            double stableDepth = result.StableDepth;
            foreach (var ray in result.Rays)
            {
                double rampDepth = Math.Min(ray.RampEndDepth, stableDepth);
                if (rampDepth <= 0 || ray.AnchorDistance <= 0 || ray.ExitDistance <= 0)
                    continue;

                var direction = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
                var end = result.AnalysisPoint + new Point64(direction, ray.ExitDistance);
                if (fractions == null)
                {
                    for (int layer = 0; layer < depthLadder.Count; layer++)
                        if (depthLadder[layer].Item1 > 0 && depthLadder[layer].Item1 < rampDepth - 1e-9)
                            requests.Add((ray, result.AnalysisPoint, end, layer));
                    continue;
                }
                var layersForRay = new HashSet<int>();
                foreach (double fraction in fractions)
                {
                    int layer = LayerIndexNearestDepth(depthLadder, fraction * rampDepth, rampDepth);
                    if (layer >= 0 && layersForRay.Add(layer))
                        requests.Add((ray, result.AnalysisPoint, end, layer));
                }
            }
        }
        if (requests.Count == 0)
            return;

        var samples = new Dictionary<Ray, List<(double, double)>>();
        foreach (var group in Enumerable.Range(0, requests.Count).GroupBy(k => requests[k].layer))
        {
            var members = group.ToList();
            var entry = new double[members.Count];
            var found = new bool[members.Count];
            var rays = members.Select((k, j) => ((long)j + 1, requests[k].origin, requests[k].end)).ToList();
            StreamChunkedIntersections(depthLadder[group.Key].Item2, rays, ChunkSizeShortRays, (tag, path) =>
            {
                int j = (int)(tag - 1);
                double distance = Math.Sqrt(Clipper.DistanceSqr(requests[members[j]].origin, path[0])) * Clipper2MMSCale;
                if (!found[j] || distance < entry[j])
                {
                    entry[j] = distance;
                    found[j] = true;
                }
            });

            double depth = depthLadder[group.Key].Item1;
            for (int j = 0; j < members.Count; j++)
            {
                var ray = requests[members[j]].ray;
                if (!found[j] || entry[j] <= 0 || entry[j] >= ray.AnchorDistance)
                    continue; // no sample strictly between the tip and where the ray reaches its depth
                if (!samples.TryGetValue(ray, out var list))
                    samples[ray] = list = new List<(double, double)>();
                list.Add((entry[j], depth));
            }
        }

        foreach (var (ray, list) in samples)
            ray.DepthProfile = list.OrderBy(t => t.Item1).ThenByDescending(t => t.Item2).ToArray();
    }

    // The ladder level whose depth is nearest the target, strictly between the surface and rampDepth, or -1.
    internal static int LayerIndexNearestDepth(List<(double, Paths64)> depthLadder, double target, double rampDepth)
    {
        int best = -1;
        double bestDelta = double.MaxValue;
        for (int i = 0; i < depthLadder.Count; i++)
        {
            double depth = depthLadder[i].Item1;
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
    /// The contour bound of a ray, in the contour's units: how far along the ray, from its origin, the ray stays
    /// within the convex hull of the point's own contour - where it leaves the hull, 0 where it never enters it. Not
    /// how far the contour reaches in the ray's direction anywhere across it: on a long straight wall that is the
    /// wall's far end, and a ray running along the wall at a slant curled all along its walk however wide the wall,
    /// the wider the further (tilted walls 2 to 60mm wide: the FE stops growing past 8 to 15mm, the model did not).
    /// </summary>
    /// <param name="hull">The contour's convex hull, anticlockwise - see ConvexHull.</param>
    internal static double HullExitAlong(Path64 hull, Point64 origin, double orientation)
    {
        double dx = Math.Cos(orientation), dy = Math.Sin(orientation);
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

    /// <summary>The contour bound of every result's ray, in mm, for the contours' hulls built once each.</summary>
    internal static Func<int, double, double> ContourBounds(List<PointRays> results, List<Path64> contourPaths, double mmPerUnit)
    {
        var hulls = new Dictionary<Path64, Path64>(ReferenceEqualityComparer.Instance);
        return (i, orientation) =>
        {
            if (!hulls.TryGetValue(contourPaths[i], out var hull))
                hulls[contourPaths[i]] = hull = ConvexHull(contourPaths[i]);
            return hull.Count < 3 ? 0 : HullExitAlong(hull, results[i].AnalysisPoint, orientation) * mmPerUnit;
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

    // Indices of the slices to probe, shallowest first, spaced at least the given distance apart. The deepest
    // slice is included whatever the spacing. A non-positive distance probes every slice.
    private static IEnumerable<int> SliceVisitOrder(List<(double depth, Paths64 slice)> rawSlices, double minSpacingMm)
    {
        double lastDepth = double.NegativeInfinity;
        for (int s = rawSlices.Count - 1; s >= 0; s--)
        {
            if (s == 0 || minSpacingMm <= 0 || rawSlices[s].depth - lastDepth >= minSpacingMm - 1e-9)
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
    /// Same as Factorize(PointRays, ...), but for a batch of ranked results.
    /// depthLadder replaces the single maxRankContour parameter: each result's own maxRankContour is derived
    /// from its StableDepth exactly the way the call site used to do it -
    /// depthLadder.First(t => t.Item1 <= result.StableDepth).Item2 - so results sharing the same StableDepth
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
    /// CastRays's list overload), so the flat Clipper output can be split back out
    /// per (result, ray, direction) after the batched Execute.
    /// </summary>
    /// <param name="contourPoints">Each result's contour point, the free edge its analysis point sits in from - see
    /// FactorizeTipSide.</param>
    public List<FactorizedPointRays> Factorize(List<PointRays> originalResults,
        LayerRegion layerRegion, int rayCount, double maxRayLength, double contourOffset, IReadOnlyList<Point64>? contourPoints = null)
    {
        int n = originalResults.Count;
        var results = new List<FactorizedPointRays>(n);
        if (n == 0)
            return results;

        double angleStep = Math.PI * 2 / rayCount;
        int clipperUnitLength = (int)Math.Round(1.0 / Clipper2MMSCale); // matches ComputSingleLayerRayCastInAllDirections exactly

        // ---- Part A: "center" ray-fan, one per result (ray-invariant), always cast against layerRegion. ----
        var centerRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();
        for (int i = 0; i < n; i++)
        {
            var origin = originalResults[i].AnalysisPoint;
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

        var centerResultPerAnalysis = new RayFan[n];
        for (int i = 0; i < n; i++)
        {
            var orientation2Distance = new List<(double, double)>(rayCount);
            for (int d = 0; d < rayCount; d++)
                orientation2Distance.Add((d * angleStep, centerDistances[i * rayCount + d]));
            centerResultPerAnalysis[i] = new RayFan(orientation2Distance);
        }

        // ---- Part B: the overhang and mid region ray-fans, one each per (result, ray), from those parts' middles -
        // see FactorizeTipSide and RegionMiddles. A ray with no mid region casts its mid fan from the overhang's middle
        // and takes no factor from it. One shared clip region means each is a single batch.
        var requestOwners = new List<(int resultIndex, int rayIndex)>();
        var requestSides = new List<(double normal, double midSide)>();
        var midRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();
        var overhangRays = new List<(long tag, Point64 origin, Point64 rayEnd)>();

        for (int i = 0; i < n; i++)
        {
            var rays = originalResults[i].Rays;
            var analysisPoint = originalResults[i].AnalysisPoint;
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
                var (normal, offset) = InwardNormal(analysisPoint, contourPoints?[i], ray.Orientation, Clipper2MMSCale);
                var (overhang, mid, midSide) = RegionMiddles(ray, normal, offset, edgeBehind);
                requestSides.Add((normal, midSide));

                var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), ray.Orientation);
                var overhangMiddle = analysisPoint + new Point64(rayDirection, overhang);
                var midMiddle = double.IsNaN(mid) ? overhangMiddle : analysisPoint + new Point64(rayDirection, mid);

                for (int d = 0; d < rayCount; d++)
                {
                    long tag = requestIndex * (long)rayCount + d + 1;
                    var dir = RotateNormal(new Point64(clipperUnitLength, 0), d * angleStep);
                    var vec = new Point64(dir, maxRayLength);
                    midRays.Add((tag, midMiddle, new Point64(midMiddle.X + vec.X, midMiddle.Y + vec.Y)));
                    overhangRays.Add((tag, overhangMiddle, new Point64(overhangMiddle.X + vec.X, overhangMiddle.Y + vec.Y)));
                }
            }
        }

        var overhangFactorByRequest = new double[requestOwners.Count];
        var midFactorByRequest = new double[requestOwners.Count];
        if (requestOwners.Count > 0)
        {
            var overhangDistances = BatchFirstContourIntersections(layerRegion.ContourAndHoles, overhangRays);
            var midDistances = BatchFirstContourIntersections(layerRegion.ContourAndHoles, midRays);
            for (int requestIndex = 0; requestIndex < requestOwners.Count; requestIndex++)
            {
                var (normal, midSide) = requestSides[requestIndex];
                IEnumerable<(double, double)> Fan(double[] distances) =>
                    Enumerable.Range(0, rayCount).Select(d => (d * angleStep, distances[requestIndex * rayCount + d]));
                overhangFactorByRequest[requestIndex] = FactorizeTipSide(Fan(overhangDistances), normal);
                midFactorByRequest[requestIndex] = double.IsNaN(midSide) ? 1.0 : FactorizeTipSide(Fan(midDistances), normal, midSide);
            }
        }

        // ---- Part C: combine, per result and per ray. ----
        int request = 0;
        for (int i = 0; i < n; i++)
        {
            var rays = originalResults[i].Rays;
            var factorizedRays = new List<FactorizedRay>(rays.Count);

            for (int rIdx = 0; rIdx < rays.Count; rIdx++)
            {
                var ray = rays[rIdx];
                double centerFactor = factorizeShrinkage(ray.Orientation, centerResultPerAnalysis[i]);
                factorizedRays.Add(new FactorizedRay(ray, midFactorByRequest[request], centerFactor, overhangFactorByRequest[request]));
                request++;
            }

            results.Add(new FactorizedPointRays(factorizedRays, originalResults[i].AnalysisPoint, originalResults[i].StableDepth));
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
    /// (FactorizedRay.OverhangFactor), and around the middle of the mid region, for the anchor's motion
    /// that region drives (FactorizedRay.MidFactor).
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
    internal static (double overhang, double mid, double midSide) RegionMiddles(Ray ray, double normal,
        double offset, double edgeBehind)
    {
        double end = ray.LengthBeforeExit;
        double cos = Math.Cos(ray.Orientation - normal);
        double behind = cos > MinNormalCosine ? offset / cos : edgeBehind;
        double overhang = 0.5 * (end - behind);
        if (!(end < ray.ExitDistance - SplitToleranceMm))
            return (overhang, double.NaN, double.NaN);
        double mid = 0.5 * (end + ray.ExitDistance);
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

    internal static double factorizeShrinkage(double inwardOrientation, RayFan rayCasts)
    {


        if (rayCasts.Reaches.Count == 0)
            return 0.0; // neutral

        double eps = 1e-12;

        double num = rayCasts.Reaches
            .Sum(t => Math.Cos(t.Item1 - inwardOrientation) * t.Item2);

        double den = rayCasts.Reaches
            .Sum(t => Math.Abs(Math.Cos(t.Item1 - inwardOrientation) * t.Item2));

        if (den < eps)
            return 0.0; // no directional signal

        return num / den; // in [-1, 1]

    }


}