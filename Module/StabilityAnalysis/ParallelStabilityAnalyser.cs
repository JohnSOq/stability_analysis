using Clipper2ZLib;
using StabilityAnalysis;
using System;
using System.Collections.Generic;
using System.Collections.Concurrent;
using System.Collections.Specialized;
using System.ComponentModel.DataAnnotations;
using System.ComponentModel.Design;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Threading.Tasks;

public class ParallelStabilityAnalyser
{
    public static readonly double Accuracy = 0.001;

    // Contour sampling for analysis points. The spacing is the coarseness knob; the corner threshold is what
    // makes coarsening safe, since sharp vertices stay in the sample set at any spacing.
    private const double AnalysisPointSpacingMm = 1;
    private const double CornerPointThresholdDeg = 135;
    private const double DirectionChangeThresholdDeg = 45;
    // Depth spacing of the slices probed when checking whether a ray connects downwards to its anchor.
    // Finer costs more Clipper passes; coarser risks breaking the contact chain on a steeply tilted thin
    // wall, where the wall shifts sideways by more than its own thickness between probed slices.
    private const double ConnectivityLayerDistanceMm = 0.2;

    // A contour point needs no stability analysis at all when the material below it falls away no steeper
    // than this angle, measured from horizontal - the classic self-supporting limit. The probe depth only
    // selects which tracked layer the angle is measured against; the criterion itself is the angle, so it
    // does not shift when the layer height changes which depths the tracker happens to hold.
    private const double FullyStableWallAngleDeg = 45;
    private const double FullyStableProbeDepthMm = 0.2;

    // Contour segments shorter than this are merged away before sampling. Coordinates are quantised to 1um,
    // so anything at that scale carries no reliable direction.
    private const double MinContourSegmentLengthMm = 0.005;

    SimplifiedRayCaster _rayCaster = new SimplifiedRayCaster(Accuracy);
    public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisSettings settings, string folder)
    {

        List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l, settings.SanitizeLayerGeometry)).ToList();

        // Layer thickness comes from the slices themselves rather than a process setting: it is the gap to
        // the layer below, and for the first layer its own height above the plate. Taking it per layer means
        // a build with varying thickness needs no special handling, and the tracker's depths stay exact
        // instead of accumulating rounding from a repeated nominal step.
        double[] layerThicknesses = new double[layers.Count];
        for (int i = 0; i < layers.Count; i++)
            layerThicknesses[i] = i == 0 ? layers[0].Height : layers[i].Height - layers[i - 1].Height;
        if (layerThicknesses[0] <= 0 && layers.Count > 1)
            layerThicknesses[0] = layerThicknesses[1]; //a first slice sitting on z=0 carries no height of its own

        var bucketBuilder = new LayerBucketBuilder(ClipperLayers, layerThicknesses, settings.AnchorProbeDepthMm, new List<(double, double)> { (0.5, 0.06), (2.0, 0.15), (6.0, 0.25) });

        LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
        stabilityResults[0] = new LayerStabilityAnalysisResult(new List<SegmentStability>()); //first layer is always stable

        string allLayersFile = folder + "\\wholeJob.csv";
        File.Delete(allLayersFile);
        int layerStep = (int)Math.Max(1,Math.Round(settings.AnalysisLayerHeightMm / layerThicknesses[0]));

        var analysedLayers = new List<int>();
        for (int i = 1; i < layers.Count; i++)
        {
            if (i%layerStep==0 )//
                analysedLayers.Add(i);
        }

        // Each layer's bucket is built from scratch, so nothing ties one layer to the next and they can run
        // in parallel. The work inside a layer then stays sequential - nesting the two only oversubscribes
        // the pool. Below one layer per core that trade turns around, which is the case while developing
        // against a handful of layers, so the inner loop keeps its parallelism there instead.
        bool parallelAcrossLayers = analysedLayers.Count >= Environment.ProcessorCount;

        // Progress is reported by count rather than by layer index: the layers finish out of order, so a
        // layer number says nothing about how far along the job is.
        int completed = 0;
        int reportEvery = Math.Max(1, analysedLayers.Count / 40);
        var progressWatch = System.Diagnostics.Stopwatch.StartNew();
        Console.WriteLine($"analysing {analysedLayers.Count} of {layers.Count} layers (every {layerStep}), {(parallelAcrossLayers ? Environment.ProcessorCount + " at a time" : "one at a time")}");

        void AnalyseLayer(int i)
        {
            var relevantLayers = bucketBuilder.BuildDepthLayerBucket(i);
            var rawSlices = bucketBuilder.BuildRawSlices(i);
            stabilityResults[i] = ComputeSegmentedSpiderCantileverStabilityForLayer(relevantLayers, rawSlices, settings, i, !parallelAcrossLayers);

            int done = System.Threading.Interlocked.Increment(ref completed);
            if (done % reportEvery != 0 && done != analysedLayers.Count)
                return;

            double elapsed = progressWatch.Elapsed.TotalSeconds;
            double remaining = elapsed / done * (analysedLayers.Count - done);
            Console.WriteLine($"  {done,6}/{analysedLayers.Count} layers  {100.0 * done / analysedLayers.Count,5:F1}%" +
                              $"   z {layers[i].Height,8:F2} mm   elapsed {FormatDuration(elapsed)}   remaining ~{FormatDuration(remaining)}");
        }

        // NoBuffering hands out one layer at a time. Parallel.ForEach given a list partitions it into
        // contiguous ranges up front instead, and layer cost climbs steeply with build height, so a worker
        // holding the deep end of the range was still going long after the workers holding the shallow end
        // had finished - it cost more than half the available cores (7.8 of 20 rather than 16.9).
        if (parallelAcrossLayers)
            Parallel.ForEach(Partitioner.Create(analysedLayers, EnumerablePartitionerOptions.NoBuffering), AnalyseLayer);
        else
            foreach (int i in analysedLayers)
                AnalyseLayer(i);

        Console.WriteLine($"writing {allLayersFile} ...");

        // Export once everything is computed: the layers no longer finish in order, and appending to the one
        // file from several threads would interleave the rows.
        ParaViewExporter exporter = new ParaViewExporter();
        foreach (int i in analysedLayers)
            exporter.ExportToCSV(stabilityResults[i], allLayersFile, layers[i].Height, i, true);

        Console.WriteLine($"done: {analysedLayers.Count} layers in {FormatDuration(progressWatch.Elapsed.TotalSeconds)}");
        return stabilityResults.ToList();
    }
    private LayerStabilityAnalysisResult ComputeSegmentedSpiderCantileverStabilityForLayer(List<(double, Paths64)> depthLayers, List<(double depth, Paths64 slice)> rawSlices, StabilityAnalysisSettings settings, int layerIndex, bool parallelWithinLayer)
    {

        var topLayerRegions = LayerRegion.CreateConnectionRegions(depthLayers.Last().Item2);
        RayCantileverAnalyser analyser = new RayCantileverAnalyser();

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var perRegion = new List<(LayerRegion region,
                                  List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
                                  SegmentStability[] values,
                                  List<(Point64 analysisPoint, int contourPointIndex)> analysisPoints)>(topLayerRegions.Count);
        foreach (LayerRegion topLayerRegion in topLayerRegions)
        {
            //Compute contour points and inner normal at those points
            List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints =
                new List<(Point64 contourPoint, Point64 inwardNormal)>();
            foreach (var path in topLayerRegion.ContourAndHoles)
            {
                //sample the whole contour at a fixed spacing, keeping every sharp corner
                SampleContour(path, out var contourSamples, 0, AnalysisPointSpacingMm, CornerPointThresholdDeg, DirectionChangeThresholdDeg);
                contourPoints.AddRange(contourSamples);
            }

            SegmentStability[] stabilityRegionValues = new SegmentStability[contourPoints.Count];

            //preliminary per-point check: points that are already fully stable get resolved directly; everything
            //else is collected (with its original contour point index) so the ray casts can be batched across the set.
            var analysisPoints = new List<(Point64 analysisPoint, int contourPointIndex)>();
            for (int i = 0; i < contourPoints.Count; i++)
            {
                var (origin, inwardNormal) = contourPoints[i];
                if (topLayerRegion.Index == 0 && i == 234)
                {
                    bool unstable = true;
                }

                var analysisPoint = _rayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint(origin, inwardNormal, depthLayers, topLayerRegion, 0.3, FullyStableProbeDepthMm, FullyStableWallAngleDeg, out bool fullyStablePoint, out bool structureTooThin);
                if (fullyStablePoint)
                {
                    stabilityRegionValues[i] = CreateSegmentStability(analysisPoint, 0, 0, 0, 0,topLayerRegion.Index,i);
                }
                else
                {
                    analysisPoints.Add((analysisPoint, i));
                }
            }

            perRegion.Add((topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints));
        }

        // ---- Phase 2: the expensive batched ray casting (steps 2-5), for every region of this layer, run as
        //      ONE flat parallel loop.
        //
        //      Each work item is a partition of one region's analysis points. Two competing effects set the
        //      partition size: a partition is the unit of batching (bigger = fewer Clipper Execute calls, and
        //      crucially the depth-layer mid-search loop runs once per partition rather than once per point),
        //      but it is also the unit of parallelism (smaller = better core utilisation). Flattening across
        //      regions matters because this part typically has only a handful of regions per layer: with a
        //      separate Parallel.For per region, every region boundary was a thread barrier and small regions
        //      could not overlap with large ones. One flat loop removes those barriers and lets a big region's
        //      partitions run alongside the rest.
        //
        //      Round-robin partitioning (rather than contiguous slices) spreads spatially-adjacent points -
        //      which tend to share a StableDepth and similar workload - evenly across partitions.
        var workItems = new List<(int regionIndex, List<(Point64 analysisPoint, int contourPointIndex)> points)>();
        foreach (var (regionIndex, entry) in perRegion.Select((e, ix) => (ix, e)))
        {
            int count = entry.analysisPoints.Count;
            if (count == 0)
                continue;

            int partitionCount = Math.Clamp(count / PointsPerPartition, 1, Environment.ProcessorCount);
            if (partitionCount == 1)
            {
                workItems.Add((regionIndex, entry.analysisPoints));
                continue;
            }

            var partitions = new List<(Point64, int)>[partitionCount];
            for (int p = 0; p < partitionCount; p++)
                partitions[p] = new List<(Point64, int)>(count / partitionCount + 1);
            for (int k = 0; k < count; k++)
                partitions[k % partitionCount].Add(entry.analysisPoints[k]);

            foreach (var partition in partitions)
                workItems.Add((regionIndex, partition));
        }

        // Longest-first so big partitions start early and short ones fill the tail, rather than a long
        // partition being picked up last and leaving every other core idle while it finishes.
        workItems.Sort((a, b) => b.points.Count.CompareTo(a.points.Count));

        void RunWorkItem((int regionIndex, List<(Point64 analysisPoint, int contourPointIndex)> points) item)
        {
            var entry = perRegion[item.regionIndex];
            ProcessAnalysisPoints(item.points, entry.contourPoints, depthLayers, rawSlices, entry.region, settings, analyser, entry.values,layerIndex);
        }

        if (parallelWithinLayer)
            Parallel.ForEach(workItems, RunWorkItem);
        else
            foreach (var item in workItems)
                RunWorkItem(item);

        // ---- Phase 3: concatenate in region order (matches the original sequential region iteration). ----
        List<SegmentStability> stabilityValues = new List<SegmentStability>();
        foreach (var entry in perRegion)
            stabilityValues.AddRange(entry.values);

        return new LayerStabilityAnalysisResult(stabilityValues.ToList());
    }

    // Analysis points per parallel work item; see the Phase 2 comment for the batching/parallelism tradeoff.
    // Tuned by sweeping the full 208-layer benchmark.
    private const int PointsPerPartition = 4;

    // Steps 2-5 of ComputeSegmentedSpiderCantileverStabilityForLayer for one group of analysis points:
    // batched local-cantilever ray casts, filtering to the rays reaching each point's own max rank, batched
    // factorization, then deflection + stability per point written back into stabilityRegionValues (safe to
    // call concurrently for disjoint point groups, since each point's contourPointIndex is unique within a region).
    private void ProcessAnalysisPoints(List<(Point64 analysisPoint, int contourPointIndex)> points, List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
        List<(double, Paths64)> depthLayers, List<(double depth, Paths64 slice)> rawSlices, LayerRegion topLayerRegion, StabilityAnalysisSettings settings, RayCantileverAnalyser analyser,
        SegmentStability[] stabilityRegionValues, int layerIndex)
    {
        if (points.Count == 0)
            return;

        if (layerIndex == 2796 && topLayerRegion.Index == 1 )
        {
            bool thisOne = true;
        }

        var analysisPointList = points.Select(t => t.analysisPoint).ToList();
        var raysInAllDirections = _rayCaster.ComputeRankedRaysInAllDirections(analysisPointList, depthLayers, topLayerRegion, settings.MaxRayLengthMm, settings.RayCount, rawSlices, ConnectivityLayerDistanceMm);
        ResolveRampEndDepths(analysisPointList, raysInAllDirections, depthLayers, topLayerRegion, settings, rawSlices);

        var selectedRaysAtTip = new List<RankedRayCastResult>(raysInAllDirections.Count);
        for (int k = 0; k < raysInAllDirections.Count; k++)
        {
            RankedRayCastResult ray = raysInAllDirections[k];
            double maxDepth = ray.StableDepth;
            var raysForCantilevers = ray.Rays.Where(r => r.MaxDepth == maxDepth || r.AnchoredToGlobalMaxDepth);
            selectedRaysAtTip.Add(new RankedRayCastResult(raysForCantilevers.ToList(), ray.rayCastOrigin, maxDepth));
        }

        var factorizedRayResults = _rayCaster.FactorizeRankedRayCastResut(selectedRaysAtTip, topLayerRegion, depthLayers, settings.RayCount, settings.MaxRayLengthMm, 0);

        for (int k = 0; k < points.Count; k++)
        {
            var (analysisPoint, i) = points[k];
            if (layerIndex == 30 && topLayerRegion.Index == 3 && i == 9)
            {
                bool thisOne = true;
            }
            var (origin, _) = contourPoints[i];
            var factorizedRays = factorizedRayResults[k];

            var contourOffset = Math.Sqrt(Clipper.DistanceSqr(analysisPoint, origin)) * Accuracy;
            double deflection = analyser.ComputeDeflection(factorizedRays, settings, contourOffset);
            
            // A point can come back with no cantilever rays at all - no direction reached a stable layer
            // within the ray cap - so there is nothing to take a minimum over. Note ComputeDeflection
            // returns 0 for an empty ray set (no stiffness, no load), which would label a completely
            // unsupported point as perfectly stable: the wrong direction for a threshold check. Report it
            // as "not evaluated" instead of inventing a stable result.
            double closestAnchorDistance;
            if (factorizedRays.Rays.Count > 0)
            {
                closestAnchorDistance = factorizedRays.Rays.Min(r => r.ClosestMaxDepthIntersection);
            }
            else
            {
                closestAnchorDistance = double.NaN;
                deflection = double.NaN;
            }
            if (layerIndex == 30 && topLayerRegion.Index == 3 && i == 9)
            {
                bool thisOne = true;
            }

            stabilityRegionValues[i] = CreateSegmentStability(origin, deflection, closestAnchorDistance, 0, 0, topLayerRegion.Index,i);
        }
    }




    private static string FormatDuration(double seconds)
    {
        var t = TimeSpan.FromSeconds(seconds);
        return t.TotalHours >= 1 ? $"{(int)t.TotalHours}h{t.Minutes:00}m" : $"{t.Minutes:00}:{t.Seconds:00}";
    }


    // How many shallower cut-offs the sweep probes once a plateau has been detected. These casts are cheap -
    // the bucket is truncated, so the rays resolve on the first pass - and four of them land within 0.2% of
    // what an exact bisection for the knee gives, on 99.7% of points identically. Raising it buys accuracy
    // that nothing downstream can see.
    private const int RampSweepSteps = 4;


    // A ray is on a plateau when dropping the deepest bucket level barely moves its anchor. Comparing that
    // shift against the level spacing makes the test scale-free: an overhang at angle t moves the anchor by
    // dDepth/tan(t) per level, so requiring less than a fifth of the level spacing means steeper than about
    // 79 degrees - a wall, not a taper. Everything still analysed is shallower than 45 degrees, so an
    // ordinary overhang clears this by a wide margin.
    private const double RampPlateauFraction = 0.2;

    /// <summary>
    /// Fills MidRayRep.RampEndDepth. A ray's depth profile rises while it is still inside the feature it
    /// started on and then goes flat as soon as it meets something deep, because the bucket regions are
    /// nested and a deep body lies inside every level above it. That plateau is the body, not the feature.
    ///
    /// One extra cast decides whether any ray in the group is on a plateau at all; only then is it worth
    /// sweeping for where the rise ended. Without that test the sweep would trim every ordinary overhang to
    /// the first cut-off it tried, since a rising profile always reports a nearer anchor one level down.
    /// </summary>
    private void ResolveRampEndDepths(List<Point64> analysisPoints, List<RankedRayCastResult> rays,
        List<(double, Paths64)> depthLayers, LayerRegion topLayerRegion, StabilityAnalysisSettings settings,
        List<(double depth, Paths64 slice)> rawSlices)
    {
        if (rays.Count == 0 || depthLayers.Count < 3)
            return;

        double fullDepth = depthLayers[0].Item1;
        double levelStep = fullDepth - depthLayers[1].Item1;
        if (fullDepth <= 0 || levelStep <= 0)
            return;

        // Only rays that actually bottom out on the deepest bucket level can be sitting on a deep body. One
        // that stopped shallower has already found the top of its own feature, so its rise ended naturally
        // and RampEndDepth = MaxDepth is right. Including them would read as a false plateau: dropping a
        // level above such a ray's own maximum cannot move its anchor, because it never reached that level.
        var anchorAtFull = new Dictionary<(int, double), double>();
        for (int p = 0; p < rays.Count; p++)
            foreach (var r in rays[p].Rays)
                if (r.MaxDepth >= fullDepth - 0.5 * levelStep)
                    anchorAtFull[(p, r.Orientation)] = r.ClosestMaxDepthIntersection;

        if (anchorAtFull.Count == 0)
            return;

        var oneLevelUp = _rayCaster.ComputeRankedRaysInAllDirections(analysisPoints, depthLayers.Skip(1).ToList(),
            topLayerRegion, settings.MaxRayLengthMm, settings.RayCount, rawSlices, ConnectivityLayerDistanceMm);

        var onPlateau = new HashSet<(int, double)>();
        for (int p = 0; p < oneLevelUp.Count; p++)
            foreach (var r in oneLevelUp[p].Rays)
            {
                var key = (p, r.Orientation);
                if (r.MaxDepth > 0 && anchorAtFull.TryGetValue(key, out double full)
                    && full - r.ClosestMaxDepthIntersection < RampPlateauFraction * levelStep)
                    onPlateau.Add(key);
            }

        if (onPlateau.Count == 0)
            return;

        // Only the points that actually carry a plateau ray go into the sweep. The sweep writes nothing to
        // any other ray, so this changes no result - it just keeps the batches from carrying points that
        // have already been decided.
        var sweptPointIndices = onPlateau.Select(k => k.Item1).Distinct().OrderBy(i => i).ToList();
        var sweptPoints = sweptPointIndices.Select(i => analysisPoints[i]).ToList();

        var rampEnd = new Dictionary<(int, double), double>();
        for (int step = 1; step < RampSweepSteps; step++)
        {
            double target = fullDepth * (RampSweepSteps - step) / (double)RampSweepSteps;
            int cut = 0;
            while (cut < depthLayers.Count - 2 && depthLayers[cut].Item1 > target)
                cut++;
            if (cut == 0)
                continue;

            var shallower = _rayCaster.ComputeRankedRaysInAllDirections(sweptPoints, depthLayers.Skip(cut).ToList(),
                topLayerRegion, settings.MaxRayLengthMm, settings.RayCount, rawSlices, ConnectivityLayerDistanceMm);

            for (int q = 0; q < shallower.Count; q++)
            {
                int p = sweptPointIndices[q];
                foreach (var r in shallower[q].Rays)
                {
                    var key = (p, r.Orientation);
                    if (!onPlateau.Contains(key) || rampEnd.ContainsKey(key))
                        continue;
                    if (r.MaxDepth > 0 && anchorAtFull.TryGetValue(key, out double full)
                        && r.ClosestMaxDepthIntersection < full - RampPlateauFraction * levelStep)
                        rampEnd[key] = r.MaxDepth;
                }
            }
        }

        for (int p = 0; p < rays.Count; p++)
            foreach (var r in rays[p].Rays)
                if (rampEnd.TryGetValue((p, r.Orientation), out double d))
                    r.RampEndDepth = d;
    }

    private SegmentStability CreateSegmentStability(Point64 origin, double deformation, double shortestDistanceToMid, double distanceToContour, double inwardDistanceToMid, int regionIndex,int pointIndex)
    {

        Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };

        StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0, deformation, inwardDistanceToMid, false, false, false);
        return new SegmentStability(center, stabilityValues,regionIndex,pointIndex);
    }

    /// <summary>
    /// Samples analysis points along a whole closed contour at approximately <paramref name="spacing"/>
    /// intervals, plus any vertex that two geometric criteria mark as critical - those are kept no matter how
    /// coarse the spacing gets:
    ///
    ///  1. Sharp corners: a single vertex whose interior angle is below
    ///     <paramref name="cornerPointThresholdDeg"/>. These are the least supported spots on the contour
    ///     (tips and spikes).
    ///  2. Accumulated direction change: a vertex where the contour direction has swung more than
    ///     <paramref name="directionChangeThresholdDeg"/> away from the direction it had at the previous
    ///     forced sample. Criterion 1 alone is blind to a "smooth" corner - a 90 degree turn subdivided into
    ///     100 shallow segments trips no single-vertex test, yet the turn is just as critical - so this
    ///     criterion walks the contour and forces a fresh sample every time the heading drifts too far.
    ///
    /// The remaining points are then filled in between consecutive forced samples, each stretch split into
    /// equal steps of at most <paramref name="spacing"/>, so the forced samples stay exact and the fill stays
    /// evenly spread. Note the fill points deliberately do NOT reset the criterion-2 heading reference: on a
    /// gently curving contour the spacing already covers the curve, and resetting there would only add
    /// redundant points.
    ///
    /// Both angles are measured on the material side. Clipper orients these contours so the material is
    /// always to the left of travel - counter-clockwise for outer contours, clockwise for holes - so the same
    /// test works for both: a straight contour measures 180 degrees, a sharp material tip approaches 0, and a
    /// hole's corner measures 270 degrees (correctly *not* treated as a critical point).
    /// </summary>
    /// <param name="path">Closed contour; the repeated closing vertex is optional.</param>
    /// <param name="originsAndNormals">Sample points paired with their inward (into-material) unit normal.</param>
    /// <param name="offset">Inward offset in mm applied to every sample along its own normal.</param>
    /// <param name="spacing">Target distance in mm between successive samples.</param>
    /// <param name="cornerPointThresholdDeg">Interior angle in degrees below which a vertex is always sampled.</param>
    /// <param name="directionChangeThresholdDeg">
    /// Heading change in degrees, accumulated since the previous forced sample, that forces a new one.
    /// This is scale free: it bounds how far the contour can turn between samples regardless of how finely
    /// the turn is subdivided, so a small rounded feature gets roughly 360/threshold points around it.
    /// </param>
    private static void SampleContour(Path64 path, out List<(Point64, Point64)> originsAndNormals,
        double offset, double spacing, double cornerPointThresholdDeg, double directionChangeThresholdDeg)
    {
        originsAndNormals = new List<(Point64, Point64)>();

        if (spacing <= 0)
            throw new ArgumentOutOfRangeException(nameof(spacing), spacing, "Spacing must be positive.");

        // Drop the repeated closing vertex and any segment too short to carry a meaningful direction.
        // Slicing leaves behind micro-segments a single coordinate unit long; their direction is quantisation
        // noise, and a vertex next to one gets a normal built from that noise. That produced normals pointing
        // out of the region, which made the inward offset fail, which left a zero-length cantilever and an
        // infinite stiffness downstream. Merging them away is the fix at source.
        double minSegmentSqr = Math.Pow(MinContourSegmentLengthMm / Accuracy, 2);
        var vertices = new List<Point64>(path.Count);
        foreach (var point in path)
        {
            if (vertices.Count == 0 || Clipper.DistanceSqr(vertices[vertices.Count - 1], point) >= minSegmentSqr)
                vertices.Add(point);
        }
        // the closing segment has to clear the same bar, otherwise the wrap-around direction is noise too
        while (vertices.Count >= 2 && Clipper.DistanceSqr(vertices[0], vertices[vertices.Count - 1]) < minSegmentSqr)
            vertices.RemoveAt(vertices.Count - 1);

        int n = vertices.Count;
        if (n < 3)
            return; // not a contour

        // Per-segment geometry. Segment k runs from vertex k to vertex k+1 (wrapping at the end).
        var segmentLengthMm = new double[n];
        var segmentNormal = new Point64[n];
        var arcAtVertexMm = new double[n];
        double perimeterMm = 0;
        for (int k = 0; k < n; k++)
        {
            Point64 a = vertices[k], b = vertices[(k + 1) % n];
            arcAtVertexMm[k] = perimeterMm;
            segmentLengthMm[k] = Math.Sqrt(Clipper.DistanceSqr(a, b)) * Accuracy;
            segmentNormal[k] = Normalize(new Point64(a.Y - b.Y, b.X - a.X)); // left of travel = into the material
            perimeterMm += segmentLengthMm[k];
        }

        if (perimeterMm <= 0)
            return;

        // --- Criterion 1: sharp corners. Purely local, so it does not depend on where the walk below starts.
        var mustSample = new bool[n];
        for (int k = 0; k < n; k++)
        {
            int previous = (k - 1 + n) % n;
            Point64 before = vertices[previous], at = vertices[k], after = vertices[(k + 1) % n];

            double inX = at.X - before.X, inY = at.Y - before.Y;
            double outX = after.X - at.X, outY = after.Y - at.Y;

            // Signed left-turn angle from the incoming to the outgoing segment; interior angle is its
            // supplement, so a left turn (into the material) sharpens the corner.
            double turnDeg = Math.Atan2(inX * outY - inY * outX, inX * outX + inY * outY) * 180.0 / Math.PI;
            if (180.0 - turnDeg < cornerPointThresholdDeg)
                mustSample[k] = true;
        }

        // --- Criterion 2: accumulated direction change since the last forced sample. Anchor the walk on a
        // sharp corner when there is one, so the result does not depend on an arbitrary starting vertex.
        // The anchor itself is always sampled: the walk measures drift forward from it and stops before
        // coming back round, so without a sample there the closing stretch of the loop would be the one
        // place the drift bound does not hold (a smooth closed contour would get one oversized gap).
        int anchor = Array.IndexOf(mustSample, true);
        if (anchor < 0)
            anchor = 0;
        mustSample[anchor] = true;

        double referenceX = vertices[(anchor + 1) % n].X - vertices[anchor].X;
        double referenceY = vertices[(anchor + 1) % n].Y - vertices[anchor].Y;
        for (int step = 1; step < n; step++)
        {
            int k = (anchor + step) % n;
            double dirX = vertices[(k + 1) % n].X - vertices[k].X;
            double dirY = vertices[(k + 1) % n].Y - vertices[k].Y;

            if (!mustSample[k])
            {
                // Unsigned angle between this segment and the heading at the last forced sample, so a swing
                // out and back (an S-bend returning to the same heading) does not accumulate spuriously.
                double deviationDeg = Math.Abs(Math.Atan2(referenceX * dirY - referenceY * dirX,
                                                          referenceX * dirX + referenceY * dirY)) * 180.0 / Math.PI;
                if (deviationDeg > directionChangeThresholdDeg)
                    mustSample[k] = true;
            }

            if (mustSample[k])
            {
                referenceX = dirX;
                referenceY = dirY;
            }
        }

        // Collect the forced samples. Ascending k keeps them sorted by arc length.
        var forcedArcMm = new List<double>();
        var forcedPoint = new List<Point64>();
        var forcedNormal = new List<Point64>();
        for (int k = 0; k < n; k++)
        {
            if (!mustSample[k])
                continue;

            // Bisector of the two adjacent inward normals. It collapses only on a 180-degree reversal
            // (a zero-width spike), where the outgoing segment's normal is the sensible stand-in.
            Point64 bisector = segmentNormal[(k - 1 + n) % n] + segmentNormal[k];
            forcedArcMm.Add(arcAtVertexMm[k]);
            forcedPoint.Add(vertices[k]);
            forcedNormal.Add(Clipper.DistanceSqr(bisector, new Point64(0, 0)) > 0 ? Normalize(bisector) : segmentNormal[k]);
        }

        // Sample positions along the perimeter: every forced vertex, plus evenly spaced fill between them.
        // forcedIndex >= 0 marks a forced sample, -1 a fill point taken from the segment it lands on.
        // The anchor guarantees at least one forced sample, so this always has something to span between.
        var samples = new List<(double arcMm, int forcedIndex)>();
        for (int i = 0; i < forcedArcMm.Count; i++)
        {
            samples.Add((forcedArcMm[i], i));

            // Distance to the next forced sample, wrapping past the start of the loop. With a single
            // forced sample this is the whole perimeter.
            double gapMm = forcedArcMm[(i + 1) % forcedArcMm.Count] - forcedArcMm[i];
            if (gapMm <= 0)
                gapMm += perimeterMm;

            int count = Math.Max(1, (int)Math.Round(gapMm / spacing));
            for (int j = 1; j < count; j++)
                samples.Add(((forcedArcMm[i] + j * gapMm / count) % perimeterMm, -1));
        }

        samples.Sort((x, y) => x.arcMm.CompareTo(y.arcMm));

        // Walk the sorted samples once, advancing a single segment cursor.
        originsAndNormals.Capacity = samples.Count;
        int segment = 0;
        foreach (var (arcMm, forcedIndex) in samples)
        {
            while (segment < n - 1 && arcMm >= arcAtVertexMm[segment] + segmentLengthMm[segment])
                segment++;

            Point64 origin, inwardNormal;
            if (forcedIndex >= 0)
            {
                origin = forcedPoint[forcedIndex];
                inwardNormal = forcedNormal[forcedIndex];
            }
            else
            {
                double t = Math.Clamp((arcMm - arcAtVertexMm[segment]) / segmentLengthMm[segment], 0, 1);
                Point64 a = vertices[segment], b = vertices[(segment + 1) % n];
                origin = new Point64(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
                inwardNormal = segmentNormal[segment];
            }

            originsAndNormals.Add((origin + new Point64(inwardNormal, offset), inwardNormal));
        }
    }


    private static Point64 Normalize(Point64 vector)
    {
        var dx = vector.X;
        var dy = vector.Y;
        var length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
        return new Point64(vector, 1.0 / length);
    }

    private Paths64 CreateClipperPaths(PolylineLayer layer, bool sanitize)
    {
        List<Path64> paths = new List<Path64>();
        foreach (var layerPolyline in layer.Polylines)
        {
            List<Point64> points = new List<Point64>();
            foreach (var point in layerPolyline.Points)
            {
                points.Add(new Point64((long)(point.X / Accuracy), (long)(point.Y / Accuracy)));
            }

            paths.Add(new Path64(points));
        }

        var layerPaths = new Paths64(paths);
        // NonZero is what makes this a sanitization rather than a reinterpretation: overlapping outers merge
        // into one filled region, which is the same convention every Clipper call in the analysis already
        // uses. It also normalises orientation, so a hole only stays a hole if it is wound against its outer.
        return sanitize ? Clipper.Union(layerPaths, FillRule.NonZero) : layerPaths;
    }

}





