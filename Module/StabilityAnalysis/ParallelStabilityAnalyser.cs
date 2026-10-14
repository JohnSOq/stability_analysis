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
    internal const double AnalysisPointSpacingMm = 1;

    // The depth ladder's spacing: down to each depth, its levels this far apart.
    private static readonly (double depth, double step)[] LadderResolution = { (1.0, 0.1), (2.0, 0.2), (6.0, 0.3), (100.0, 0.5) };
    private const double CornerPointThresholdDeg = 135;
    private const double DirectionChangeThresholdDeg = 45;
    // Depth spacing of the slices probed when checking whether a ray connects downwards to its anchor.
    // Finer costs more Clipper passes; coarser risks breaking the contact chain on a steeply tilted thin
    // wall, where the wall shifts sideways by more than its own thickness between probed slices.
    private const double ConnectivityLayerDistanceMm = 0.1;
    // Where between tip and anchor each cantilever's depth profile is sampled with DepthProfileResolution.TwoSamples,
    // as fractions of its ramp depth; see PolygonRayCaster.SampleDepthProfiles.
    private static readonly double[] ProfileSampleFractions = { 1.0 / 3.0, 2.0 / 3.0 };

    // A contour point needs no stability analysis at all when the material below it falls away no steeper
    // than this angle, measured from horizontal - the classic self-supporting limit. The probe depth only
    // selects which tracked layer the angle is measured against; the criterion itself is the angle, so it
    // does not shift when the layer height changes which depths the tracker happens to hold.
    private const double FullyStableWallAngleDeg = 45;
    private const double FullyStableProbeDepthMm = 0.2;

    // Contour segments shorter than this are merged away before sampling. Coordinates are quantised to 1um,
    // so anything at that scale carries no reliable direction.
    private const double MinContourSegmentLengthMm = 0.005;

    PolygonRayCaster _rayCaster = new PolygonRayCaster(Accuracy);

    /// <summary>Where the run spends its time, stage by stage - see PerformanceProfile.</summary>
    public PerformanceProfile Profile { get; } = new();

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

        var ladderBuilder = new DepthLadderBuilder(ClipperLayers, layerThicknesses, settings.ProbeWindowMm, LadderResolution.ToList());

        LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
        stabilityResults[0] = new LayerStabilityAnalysisResult(new List<SegmentStability>()); //first layer is always stable

        string allLayersFile = folder + "\\wholeJob.csv";
        File.Delete(allLayersFile);
        int layerStep = (int)Math.Max(1,Math.Round(settings.AnalysisLayerHeightMm / layerThicknesses[0]));

        var analysedLayers = new List<int>();
        for (int i = 1; i < layers.Count; i++)
        {
            if (i%layerStep==0)//
                analysedLayers.Add(i);
        }

        if (settings.AnalysisType == StabilityAnalysisType.DepthGrid)
        {
            AnalyseOnDepthGrid(layers, ClipperLayers, ladderBuilder, analysedLayers, settings, stabilityResults);
            Console.WriteLine($"writing {allLayersFile} ...");
            using (Profile.Measure("point cloud export"))
            {
                ParaViewExporter gridExporter = new ParaViewExporter();
                foreach (int i in analysedLayers)
                    gridExporter.ExportToCSV(stabilityResults[i], allLayersFile, layers[i].Height, i, true);
            }
            return stabilityResults.ToList();
        }

        // Each layer's ladder is built from scratch, so nothing ties one layer to the next and they can run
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
            var depthLadder = ladderBuilder.BuildDepthLadder(i);
            var rawSlices = ladderBuilder.BuildRawSlices(i);
            stabilityResults[i] = ComputeSegmentedSpiderCantileverStabilityForLayer(depthLadder, rawSlices, settings, i, !parallelAcrossLayers);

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
    /// <summary>
    /// The analysis with the rays cast on a DepthMap - see GridRayCaster. The map holds each cell's layer
    /// history, so it is built up one layer after another and every analysed layer is taken as the sweep
    /// passes it, its points in parallel. Of the depth ladder only the two entries the fully stable check
    /// reads are still built as polygons.
    /// </summary>
    private void AnalyseOnDepthGrid(IReadOnlyList<PolylineLayer> layers, List<Paths64> clipperLayers, DepthLadderBuilder ladderBuilder,
        List<int> analysedLayers, StabilityAnalysisSettings settings, LayerStabilityAnalysisResult[] stabilityResults)
    {
        DepthMap map;
        using (Profile.Measure("depth map create"))
            map = DepthMap.Create(clipperLayers, settings.DepthGridCellMm / Accuracy);
        map.Profile = Profile;

        // Each raw layer's boundary on an edge grid, for the exact tests the grid caster makes - built when first
        // asked for, and kept until the layer drops out of the bottom of the window, which only ever moves up. Kept
        // only while asked for, from one analysed layer to the next, they were built again and again: 200 builds per
        // analysed layer on GMPPU, with the threads needing one waiting on it.
        var layerGrids = new System.Collections.Concurrent.ConcurrentDictionary<int, Lazy<EdgeGrid>>();
        Func<int, Lazy<EdgeGrid>> build = k => new Lazy<EdgeGrid>(() =>
        {
            long started = System.Diagnostics.Stopwatch.GetTimestamp();
            var edgeGrid = new EdgeGrid(clipperLayers[k]);
            Profile.AddThreadTime("  edge grid build", started);
            return edgeGrid;
        });
        EdgeGrid LayerGrid(int j) => (layerGrids.TryGetValue(j, out var held) ? held : layerGrids.GetOrAdd(j, build)).Value;
        int done = 0, reportEvery = Math.Max(1, analysedLayers.Count / 40);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Console.WriteLine($"analysing {analysedLayers.Count} of {layers.Count} layers on a {map.Nx} x {map.Ny} depth grid " +
                          $"({map.Cell * Accuracy:F3} mm cells), one layer at a time with its points in parallel");
        // The anchor path field reads only the slices: it runs ahead of the analysis on its own, handing over each
        // analysed layer's distances. Its bottom moves were a third of the run while it kept step.
        var fieldLayers = new System.Collections.Concurrent.BlockingCollection<AnchorPathField.LayerDistances>(AnchorPathLayersAhead);
        Task? fieldAhead = null;
        using var stopField = new CancellationTokenSource();
        // The fields of the analysed layers down to probe depth below the newest, oldest first. A ray whose walk ends
        // below the top layer is completed by the path from there, in the field of the layer at that height - taken
        // when that layer was the newest, so to probe depth below it rather than below the current top layer; see
        // FindAnchorPathSwitches for how that is evened out. The current window's own distances, to probe depth below
        // the top layer, would mean keeping the field in step with the analysis instead of running ahead: about a
        // minute more on GMPPU, nearly doubling the run.
        var savedFields = new List<AnchorPathField.LayerDistances>();
        if (settings.AnchorPath != AnchorPathMode.Off)
        {
            var field = CreateAnchorPathField(clipperLayers, settings);
            field.Profile = Profile;
            fieldAhead = Task.Run(() =>
            {
                try
                {
                    foreach (int i in analysedLayers)
                    {
                        using (Profile.Measure("anchor path field add (ahead)"))
                            field.Add(clipperLayers[i], layers[i].Height);
                        fieldLayers.Add(field.NewestLayerDistances(), stopField.Token);
                    }
                }
                catch (OperationCanceledException) when (stopField.IsCancellationRequested)
                {
                }
                finally
                {
                    fieldLayers.CompleteAdding();
                }
            });
        }

        // Each layer's own part of the analysis reads only the slices, not the map: its probe levels, its contour
        // points with the fully stable check, and its regions' edge grids. Prepared ahead, a batch of layers at a time
        // in parallel while the batch before is analysed. The probe levels alone - two intersections of whole slices
        // - were a quarter of the run on a large part, one layer after another.
        int batchSize = Environment.ProcessorCount;
        Task<PreparedLayer[]> PrepareBatch(int start) => Task.Run(() =>
        {
            var prepared = new PreparedLayer[Math.Clamp(analysedLayers.Count - start, 0, batchSize)];
            Parallel.For(0, prepared.Length, b =>
            {
                long started = System.Diagnostics.Stopwatch.GetTimestamp();
                prepared[b] = PrepareLayer(ladderBuilder.BuildProbeLevels(analysedLayers[start + b], FullyStableProbeDepthMm), true);
                Profile.AddThreadTime("prepare layer (ahead)", started);
            });
            return prepared;
        });
        var preparedBatch = PrepareBatch(0);
        var nextPreparedBatch = PrepareBatch(batchSize);

        // The map takes the layers up to the next analysed one - their regions, what they stand on, their stretches -
        // while this one's points are analysed, which read only its cells: the cells are written once they are done.
        int mapped = 0;
        void MapUpTo(int layer)
        {
            using (Profile.Measure("depth map add"))
                for (; mapped <= layer; mapped++)
                    map.Add(mapped, clipperLayers[mapped], onPlate: mapped == 0, deferCells: true);
        }
        var mappedAhead = Task.CompletedTask;
        try
        {
            foreach (int i in analysedLayers)
            {
                using (Profile.Measure("depth map wait"))
                    mappedAhead.Wait();
                MapUpTo(i);
                using (Profile.Measure("depth map cells"))
                    map.ApplyDeferredCells();

                PreparedLayer prepared;
                GridRayCaster grid;
                using (Profile.Measure("prepared layer wait + grid caster"))
                {
                    if (done > 0 && done % batchSize == 0)
                    {
                        preparedBatch = nextPreparedBatch;
                        nextPreparedBatch = PrepareBatch(done + batchSize);
                    }
                    prepared = preparedBatch.Result[done % batchSize];
                    var levels = ladderBuilder.LadderLevels(i);
                    grid = new GridRayCaster(map, i, levels, ladderBuilder.SliceLevels(i), Accuracy, LayerGrid);
                    grid.UseRegionEdgeGrids(prepared.RegionGrids);
                }
                if (fieldAhead != null)
                    using (Profile.Measure("anchor path field wait"))
                    {
                        if (!fieldLayers.TryTake(out var newest, Timeout.Infinite))
                        {
                            fieldAhead.Wait(); // throws what stopped it
                            throw new InvalidOperationException("The anchor path field stopped short of the analysed layers.");
                        }
                        savedFields.Add(newest);
                        // down to the last one at or below probe depth under the newest
                        while (savedFields.Count > 1 && savedFields[1].Height <= newest.Height - settings.ProbeWindowMm)
                            savedFields.RemoveAt(0);
                    }
                var anchorPaths = fieldAhead != null ? savedFields : null;
                int nextAnalysed = done + 1 < analysedLayers.Count ? analysedLayers[done + 1] : i;
                stabilityResults[i] = AnalysePreparedLayer(prepared, null, settings, i, true, grid, anchorPaths,
                    beforePoints: () => mappedAhead = Task.Run(() => MapUpTo(nextAnalysed)));
                int windowBottom = Math.Min(ladderBuilder.SliceLevels(i).Min(level => level.layer), ladderBuilder.LadderLevels(i).Min(level => level.birthLayer));
                foreach (int k in layerGrids.Keys)
                    if (k < windowBottom)
                        layerGrids.TryRemove(k, out _);

                done++;
                if (done % reportEvery == 0 || done == analysedLayers.Count)
                {
                    double elapsed = watch.Elapsed.TotalSeconds;
                    Console.WriteLine($"  {done,6}/{analysedLayers.Count} layers  {100.0 * done / analysedLayers.Count,5:F1}%" +
                                      $"   z {layers[i].Height,8:F2} mm   elapsed {FormatDuration(elapsed)}   remaining ~{FormatDuration(elapsed / done * (analysedLayers.Count - done))}");
                }
            }
        }
        finally
        {
            stopField.Cancel(); // a field still running ahead is not waited for
        }
        Console.WriteLine($"done: {analysedLayers.Count} layers in {FormatDuration(watch.Elapsed.TotalSeconds)}");
    }

    private LayerStabilityAnalysisResult ComputeSegmentedSpiderCantileverStabilityForLayer(List<(double, Paths64)> depthLadder, List<(double depth, Paths64 slice)>? rawSlices, StabilityAnalysisSettings settings, int layerIndex, bool parallelWithinLayer, GridRayCaster? grid = null, IReadOnlyList<AnchorPathField.LayerDistances>? anchorPaths = null)
    {
        PreparedLayer prepared;
        using (Profile.Measure("phase 1: contour, fully stable"))
            prepared = PrepareLayer(depthLadder, false);
        return AnalysePreparedLayer(prepared, rawSlices, settings, layerIndex, parallelWithinLayer, grid, anchorPaths);
    }

    /// <summary>
    /// What a layer's analysis needs from the layer alone, before the map is read: per region its contour points,
    /// which of them are fully stable, and the analysis points of the rest; with buildRegionGrids also the edge grid
    /// of every region with points to analyse, for the grid caster.
    /// </summary>
    private sealed class PreparedLayer
    {
        public readonly List<(double, Paths64)> DepthLadder;
        public readonly List<(LayerRegion region,
                              List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
                              SegmentStability[] values,
                              List<(Point64 analysisPoint, int contourPointIndex)> analysisPoints)> PerRegion = new();
        public readonly Dictionary<int, EdgeGrid> RegionGrids = new();

        public PreparedLayer(List<(double, Paths64)> depthLadder) => DepthLadder = depthLadder;
    }

    // Phase 1 of a layer's analysis: everything that reads only the layer's own depth ladder.
    private PreparedLayer PrepareLayer(List<(double, Paths64)> depthLadder, bool buildRegionGrids)
    {
        var topLayerRegions = LayerRegion.CreateConnectionRegions(depthLadder.Last().Item2);

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var prepared = new PreparedLayer(depthLadder);
        var perRegion = prepared.PerRegion;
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
                var (contourPoint, inwardNormal) = contourPoints[i];
                if (topLayerRegion.Index == 0 && i == 234)
                {
                    bool unstable = true;
                }

                var analysisPoint = _rayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint(contourPoint, inwardNormal, depthLadder, topLayerRegion, 0.3, FullyStableProbeDepthMm, FullyStableWallAngleDeg, out bool fullyStablePoint, out bool structureTooThin);
                if (fullyStablePoint)
                {
                    stabilityRegionValues[i] = CreateSegmentStability(analysisPoint, inwardNormal, 0, 0, 0, 0,topLayerRegion.Index,i);
                }
                else
                {
                    analysisPoints.Add((analysisPoint, i));
                }
            }

            if (buildRegionGrids && analysisPoints.Count > 0)
                prepared.RegionGrids[topLayerRegion.Index] = new EdgeGrid(topLayerRegion.ContourAndHoles);
            perRegion.Add((topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints));
        }
        return prepared;
    }

    // Phases 2 and 3 of a layer's analysis, once the map has reached the layer.
    private LayerStabilityAnalysisResult AnalysePreparedLayer(PreparedLayer prepared, List<(double depth, Paths64 slice)>? rawSlices,
        StabilityAnalysisSettings settings, int layerIndex, bool parallelWithinLayer, GridRayCaster? grid, IReadOnlyList<AnchorPathField.LayerDistances>? anchorPaths,
        Action? beforePoints = null)
    {
        var phase1 = Profile.Measure("phase 1: plate check, partitions");
        var depthLadder = prepared.DepthLadder;
        var perRegion = prepared.PerRegion;
        RayCantileverAnalyser analyser = new RayCantileverAnalyser();

        // Nothing joins a region to the build plate yet - an island printed in mid-air - so a deflection means
        // nothing for it. Known only on the depth grid, which follows every layer up from the plate.
        if (grid != null)
            foreach (var (topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints) in perRegion)
                if (!grid.RegionReachesPlate(topLayerRegion.Index))
                {
                    for (int i = 0; i < contourPoints.Count; i++)
                        stabilityRegionValues[i] = CreateUnsupported(contourPoints[i].contourPoint, contourPoints[i].inwardNormal, topLayerRegion.Index, i);
                    analysisPoints.Clear();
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
        phase1.Dispose();

        void RunWorkItem((int regionIndex, List<(Point64 analysisPoint, int contourPointIndex)> points) item)
        {
            var entry = perRegion[item.regionIndex];
            ProcessAnalysisPoints(item.points, entry.contourPoints, depthLadder, rawSlices, entry.region, settings, analyser, entry.values,layerIndex, grid, anchorPaths);
        }

        // what reads the map other than its cells is done
        beforePoints?.Invoke();

        using (Profile.Measure("phase 2: points"))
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

    // How many analysed layers the anchor path field may run ahead of the analysis: each one held is a copy of a
    // layer's distances.
    private const int AnchorPathLayersAhead = 64;

    // Analysis points per parallel work item; see the Phase 2 comment for the batching/parallelism tradeoff.
    // Tuned by sweeping the full 208-layer benchmark; on GMPPU smaller partitions gained 1% for a quarter more
    // work, more calls each paying the batch's own costs.
    private const int PointsPerPartition = 4;

    // Steps 2-5 of ComputeSegmentedSpiderCantileverStabilityForLayer for one group of analysis points:
    // batched local-cantilever ray casts, filtering to the rays reaching each point's own max rank, batched
    // factorization, then deflection + stability per point written back into stabilityRegionValues (safe to
    // call concurrently for disjoint point groups, since each point's contourPointIndex is unique within a region).
    private void ProcessAnalysisPoints(List<(Point64 analysisPoint, int contourPointIndex)> points, List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
        List<(double, Paths64)> depthLadder, List<(double depth, Paths64 slice)>? rawSlices, LayerRegion topLayerRegion, StabilityAnalysisSettings settings, RayCantileverAnalyser analyser,
        SegmentStability[] stabilityRegionValues, int layerIndex, GridRayCaster? grid = null, IReadOnlyList<AnchorPathField.LayerDistances>? anchorPaths = null)
    {
        if (points.Count == 0)
            return;

        if (layerIndex == 2796 && topLayerRegion.Index == 1 )
        {
            bool thisOne = true;
        }

        long time = System.Diagnostics.Stopwatch.GetTimestamp();
        void Lap(string stage)
        {
            Profile.AddThreadTime(stage, time);
            time = System.Diagnostics.Stopwatch.GetTimestamp();
        }
        var analysisPointList = points.Select(t => t.analysisPoint).ToList();
        var pointRays = grid != null
            ? grid.CastRays(analysisPointList, topLayerRegion, settings.MaxRayLengthMm, settings.RayCount)
            : _rayCaster.CastRays(analysisPointList, depthLadder, topLayerRegion, settings.MaxRayLengthMm, settings.RayCount);
        // Cap the lever here, before the factorization or the cantilever model look at these rays, so all
        // three agree on where the cantilever ends.
        foreach (var result in pointRays)
            foreach (var ray in result.Rays)
                ray.CappedAnchorDistance = Math.Min(ray.AnchorDistance, settings.AnchorDistanceCapMm);

        Lap("  cast rays");
        if (grid != null)
            grid.ResolveRampEndDepths(pointRays, RampFlatToleranceMm, KneeMinLevelsBelowOwnDepth);
        else
            ResolveRampEndDepths(analysisPointList, pointRays, depthLadder, topLayerRegion, settings);

        // Rays on a thin tilted wall pivot where the wall reaches its base, not at the wall's inner face. The
        // walk also tells how deep each ray really reaches, which picks the spider below; and where it runs on
        // past the point's own contour in the ray's direction, the cantilever only curls out to there.
        Lap("  ramp ends");
        var contourPaths = new List<Path64>(points.Count);
        for (int k = 0; k < points.Count; k++)
            contourPaths.Add(PolygonRayCaster.PathContaining(contourPoints[points[k].contourPointIndex].contourPoint,
                topLayerRegion.ContourAndHoles));
        if (grid != null)
            grid.WalkDownTiltedWalls(pointRays, contourPaths, settings.MaxRayLengthMm, ConnectivityLayerDistanceMm);
        else
            _rayCaster.WalkDownTiltedWalls(pointRays, contourPaths, rawSlices, depthLadder.Select(level => level.Item1).ToList(),
                settings.MaxRayLengthMm, ConnectivityLayerDistanceMm);

        // Which rays switch to an anchor path, with the walks done: only recorded in a dry run; otherwise each such
        // ray becomes a cantilever out to where it switches and on along its path. It curls as far as its own
        // unidirectional walk would have let it - see WalkTrace.Finish - or out to its exit where it did not walk.
        Lap("  walk");
        var switches = anchorPaths != null && grid != null ? FindAnchorPathSwitches(pointRays, grid, anchorPaths, settings) : null;
        var dryRun = switches?.Select(list => list.Select(w => (w.ray.Orientation * 180 / Math.PI, w.at, w.depth, w.path)).ToList()).ToArray();
        var switched = new HashSet<Ray>();
        if (switches != null && settings.AnchorPath == AnchorPathMode.SwitchRays)
            for (int k = 0; k < switches.Length; k++)
                foreach (var w in switches[k])
                {
                    switched.Add(w.ray);
                    SwitchToAnchorPath(w.ray, w.at, w.depth, w.path, grid!.DeepestLevelDepth);
                }

        // The spider: the rays reaching the deepest any ray of the point reaches, in the top layer or down a
        // wall.
        Lap("  anchor path switches");
        var spider = new List<PointRays>(pointRays.Count);
        foreach (var result in pointRays)
        {
            double deepest = result.Rays.Count > 0 ? result.Rays.Max(r => r.ReachedDepth) : result.StableDepth;
            var cantileverRays = result.Rays.Where(r => r.ReachedDepth >= deepest - 1e-9);
            spider.Add(new PointRays(cantileverRays.ToList(), result.AnalysisPoint, result.StableDepth));
        }

        // The cantilever's depth profile between tip and anchor, where the underside is curved rather than flat.
        var profileFractions = settings.DepthProfile == DepthProfileResolution.TwoSamples ? ProfileSampleFractions : null;
        if (grid != null)
            grid.SampleDepthProfiles(spider, profileFractions);
        else
            _rayCaster.SampleDepthProfiles(spider, depthLadder, profileFractions);

        if (grid == null && (layerIndex==129 || layerIndex==132) && topLayerRegion.Index==0)
            for (int kk = 0; kk < points.Count; kk++)
            {
                if (points[kk].contourPointIndex != 64) continue;
                var one = new List<Point64> { points[kk].analysisPoint };
                var prof = new List<(double d, double x)>();
                for (int lvl = 0; lvl < depthLadder.Count; lvl++)
                {
                    var rr = _rayCaster.CastRays(one, depthLadder.Skip(lvl).ToList(), topLayerRegion,
                        settings.MaxRayLengthMm, settings.RayCount);
                    if (rr.Count == 0) continue;
                    foreach (var ray in rr[0].Rays)
                        if (Math.Abs(ray.Orientation * 180 / Math.PI - 270) < 0.5 && ray.MaxDepth > 0)
                            prof.Add((ray.MaxDepth, ray.AnchorDistance));
                }
                var seen = new HashSet<double>();
                Console.WriteLine($"PROF L{layerIndex} ori=270 : " + string.Join("  ", prof.Where(t => seen.Add(t.d)).OrderBy(t => t.d).Select(t => $"{t.d:F2}@{t.x:F3}")));
            }

        if (switched.Count > 0)
            for (int k = 0; k < spider.Count; k++)
                KeepSwitchedStifferThanDirect(spider[k], switched, contourPoints[points[k].contourPointIndex].contourPoint, settings);

        Lap("  spider + depth profiles");
        var edgePoints = points.Select(p => contourPoints[p.contourPointIndex].contourPoint).ToList();
        var factorizedPointRays = grid != null
            ? grid.Factorize(spider, topLayerRegion, settings.RayCount, settings.MaxRayLengthMm, 0, edgePoints)
            : _rayCaster.Factorize(spider, topLayerRegion, settings.RayCount, settings.MaxRayLengthMm, 0, edgePoints);

        Lap("  factorize");
        for (int k = 0; k < points.Count; k++)
        {
            var (analysisPoint, i) = points[k];
            if (layerIndex == 30 && topLayerRegion.Index == 3 && i == 9)
            {
                bool thisOne = true;
            }
            var (contourPoint, inwardNormal) = contourPoints[i];
            var factorizedRays = factorizedPointRays[k];

            var contourOffset = Math.Sqrt(Clipper.DistanceSqr(analysisPoint, contourPoint)) * Accuracy;
            double deflection = analyser.ComputeDeflection(factorizedRays, settings, contourOffset, contourPoint);
            
            // A point can come back with no cantilever rays at all - no direction reached a stable layer
            // within the ray cap - so there is nothing to take a minimum over. Note ComputeDeflection
            // returns 0 for an empty ray set (no stiffness, no load), which would label a completely
            // unsupported point as perfectly stable: the wrong direction for a threshold check. Report it
            // as "not evaluated" instead of inventing a stable result.
            double closestAnchorDistance;
            if (factorizedRays.Rays.Count > 0)
            {
                closestAnchorDistance = factorizedRays.Rays.Min(r => r.AnchorDistance);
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

            stabilityRegionValues[i] = CreateSegmentStability(contourPoint, inwardNormal, deflection, closestAnchorDistance, 0, 0, topLayerRegion.Index,i);
            if (dryRun != null)
                stabilityRegionValues[i].AnchorPathDryRun = dryRun[k];
        }
        Lap("  deflection");
    }

    /// <summary>
    /// For every ray of every point that does not reach probe depth itself - in the top layer or by its walk - the
    /// anchor path that completes it, from where the ray ends, with at least AnchorPathMinDepthLips melt-pool lips
    /// under it - a ray pointing back out of the part ends right at its start, over the melt pool alone. A walked ray
    /// ends where its walk did - at its first bend, or where the wall ran out - at depth D below the top layer: the
    /// path starts there, in the field of the layer at that height. That field was taken when its layer was the
    /// newest, so it reaches probe depth below that layer, up to D deeper than the top layer's: its distance is scaled
    /// by the share of its depth still to go down to the top layer's probe depth - (P - D) / P, half at D = P / 2, but
    /// 1 on a part not that tall, whose fields all reach down to its first layer. Any other ray ends in the top layer:
    /// at the depth maximum where the length out to there plus the anchor path distance from there is shortest. A ray that reaches probe depth itself keeps that connection, however much
    /// longer it is. Whether a switched ray stays in the spider is decided once its cantilever is known - see
    /// KeepSwitchedStifferThanDirect.
    /// </summary>
    private static List<(Ray ray, double at, double depth, double path)>[] FindAnchorPathSwitches(
        List<PointRays> pointRays, GridRayCaster grid, IReadOnlyList<AnchorPathField.LayerDistances> fields, StabilityAnalysisSettings settings)
    {
        double deepest = grid.DeepestLevelDepth;
        double minDepth = settings.AnchorPathMinDepthLips * settings.ProcessParameters.PowderMeltPoolDepth;
        var top = fields[^1];
        AnchorPathField.LayerDistances FieldAt(double height)
        {
            var best = top;
            foreach (var field in fields)
                if (Math.Abs(field.Height - height) < Math.Abs(best.Height - height))
                    best = field;
            return best;
        }
        var result = new List<(Ray, double, double, double)>[pointRays.Count];
        for (int k = 0; k < pointRays.Count; k++)
        {
            var switches = result[k] = new List<(Ray, double, double, double)>();
            var origin = pointRays[k].AnalysisPoint;
            foreach (var ray in pointRays[k].Rays)
            {
                if (ray.ReachedDepth >= deepest - PolygonRayCaster.SliceContactToleranceMm)
                    continue;
                if (!double.IsNaN(ray.WalkEndDepth))
                {
                    double end = ray.WalkEndDistance, endDepth = ray.WalkEndDepth;
                    double ex = (origin.X + Math.Cos(ray.Orientation) * end / Accuracy) * Accuracy;
                    double ey = (origin.Y + Math.Sin(ray.Orientation) * end / Accuracy) * Accuracy;
                    var field = FieldAt(top.Height - endDepth);
                    double span = field.Height - field.BottomHeight, toGo = field.Height - (top.Height - deepest);
                    double still = span > 0 ? Math.Clamp(toGo / span, 0, 1) : 0;
                    double distance = endDepth >= minDepth ? field.DistanceNear(ex, ey) : double.PositiveInfinity;
                    if (!double.IsPositiveInfinity(distance))
                        switches.Add((ray, end, endDepth, end + distance * still));
                    continue;
                }
                double bestPath = double.PositiveInfinity, bestAt = 0, bestDepth = 0;
                foreach (var (at, depth) in grid.DepthMaximaAlong(origin, ray.Orientation, ray.ExitDistance, settings.AnchorPathCellMm))
                {
                    if (depth < minDepth)
                        continue;
                    double x = (origin.X + Math.Cos(ray.Orientation) * at / Accuracy) * Accuracy;
                    double y = (origin.Y + Math.Sin(ray.Orientation) * at / Accuracy) * Accuracy;
                    double path = at + top.DistanceAt(x, y);
                    if (path < bestPath)
                        (bestPath, bestAt, bestDepth) = (path, at, depth);
                }
                if (!double.IsPositiveInfinity(bestPath))
                    switches.Add((ray, bestAt, bestDepth, bestPath));
            }
        }
        return result;
    }

    /// <summary>
    /// The stiffness rule: drops from the spider every switched ray whose cantilever is not clearly stiffer against a
    /// force at its tip - AnchorPathStiffnessMargin times - than the stiffest direct ray of the point, one reaching
    /// probe depth without switching. A path down a 45 degree wall then stays beside a ray over a thin skin; the
    /// oblique rays of a finger, whose paths only lead back to the support the straight-on ray stands on and so come
    /// out about as stiff as it, stay out. A spider without direct rays keeps them all.
    /// </summary>
    private static void KeepSwitchedStifferThanDirect(PointRays spider, HashSet<Ray> switched, Point64 contourPoint, StabilityAnalysisSettings settings)
    {
        double nx = spider.AnalysisPoint.X - contourPoint.X, ny = spider.AnalysisPoint.Y - contourPoint.Y;
        double norm = Math.Sqrt(nx * nx + ny * ny);
        double contourOffset = norm * Accuracy;
        double Stiffness(Ray ray)
        {
            double edgeBehind = norm > 0 ? RayCantileverAnalyser.EdgeBehind(ray.Orientation, nx / norm, ny / norm, contourOffset) : 0;
            return RayCantileverAnalyser.TipStiffness(ray, settings, spider.StableDepth, contourOffset, edgeBehind);
        }
        var direct = spider.Rays.Where(r => !switched.Contains(r)).ToList();
        if (direct.Count == 0)
            return;
        double stiffest = direct.Max(Stiffness);
        spider.Rays.RemoveAll(r => switched.Contains(r) && Stiffness(r) < settings.AnchorPathStiffnessMargin * stiffest);
    }

    /// <summary>
    /// Completes a ray by its anchor path: the ray as it is out to the switch point - its own depth profile, and its
    /// walk where it walked - then a part as long as the path, along which nothing is measured. Its depth there goes
    /// on straight from the switch point at the ray's own slope up to it - the switch depth over the switch distance
    /// - but no steeper than the straight rise to probe depth at the path's end: either is a straight line from the
    /// switch point, so the weaker one is the one ending shallower, and the cantilever is never taken stiffer than
    /// that. At the path's end it steps down to probe depth: a path ends over material reaching straight down there,
    /// as a stem does. The curling part stays that of the ray's own walk - its cap node, or out to its exit where it
    /// did not walk. The ray then reaches probe depth and is in the spider until the stiffness rule - see
    /// KeepSwitchedStifferThanDirect.
    /// </summary>
    private static void SwitchToAnchorPath(Ray ray, double at, double depth, double path, double probeDepth)
    {
        double slope = at > 0 ? depth / at : 0;
        double end = Math.Min(probeDepth, depth + Math.Max(slope, 0) * (path - at));
        if (double.IsPositiveInfinity(ray.CapDistance))
            ray.CapDistance = ray.ExitDistance;
        if (!double.IsNaN(ray.WalkEndDepth) && at >= ray.AnchorDistance)
        {
            // from the end of its walk: the walk stays as it was, the path follows
            var walk = ray.WalkProfile is { Length: > 0 } && ray.WalkLength > 0 ? ray.WalkProfile : new[] { (at, depth) };
            ray.WalkProfile = walk.Concat(new[] { (path, end), (path, probeDepth) }).ToArray();
        }
        else
        {
            // from the top layer: the ray ends at the switch point
            ray.AnchorDistance = at;
            ray.CappedAnchorDistance = at;
            ray.RampEndDepth = depth;
            ray.RampNextDepth = depth;
            ray.WalkProfile = new[] { (path, end), (path, probeDepth) };
        }
        ray.WalkLength = path;
        ray.WalkDepth = probeDepth;
        ray.ReachedDepth = probeDepth;
    }

    // The anchor path field over the whole build, its window's bottom moving in the ladder's own step at the probe
    // depth - see AnchorPathField.
    private static AnchorPathField CreateAnchorPathField(List<Paths64> clipperLayers, StabilityAnalysisSettings settings)
    {
        long minX = long.MaxValue, minY = long.MaxValue, maxX = long.MinValue, maxY = long.MinValue;
        foreach (var layer in clipperLayers)
            foreach (var path in layer)
                foreach (var p in path)
                {
                    minX = Math.Min(minX, p.X); maxX = Math.Max(maxX, p.X);
                    minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y);
                }
        double bottomStep = LadderResolution[^1].step;
        foreach (var (depth, step) in LadderResolution)
            if (settings.ProbeWindowMm <= depth)
            {
                bottomStep = step;
                break;
            }
        return new AnchorPathField(minX * Accuracy, minY * Accuracy, maxX * Accuracy, maxY * Accuracy, settings.AnchorPathCellMm,
            Accuracy, settings.ProbeWindowMm, bottomStep);
    }




    private static string FormatDuration(double seconds)
    {
        var t = TimeSpan.FromSeconds(seconds);
        return t.TotalHours >= 1 ? $"{(int)t.TotalHours}h{t.Minutes:00}m" : $"{t.Minutes:00}:{t.Seconds:00}";
    }


    // How far below a ray's own maximum depth a detected knee has to sit, in ladder levels, before it counts
    // as a body rather than the ray's own taper resuming. One level is what every ray produces; a real knee
    // is several.
    private const double KneeMinLevelsBelowOwnDepth = 1.5;


    // A cut-off counts as having moved a ray's anchor, or as having dropped below its own depth, only beyond
    // this. Coordinates are quantised to 1um, so anything at that scale is noise rather than a real shift.
    private const double RampFlatToleranceMm = 0.02;

    /// <summary>
    /// Fills Ray.RampEndDepth. A ray's depth profile rises while it is still inside the feature it
    /// started on and then goes flat as soon as it meets something deep, because the ladder regions are
    /// nested and a deep body lies inside every level above it. That plateau is the body, not the feature,
    /// and taking MaxDepth as the far end of the taper would smear the body's depth back along it.
    ///
    /// Each ray is judged against its OWN maximum depth, not the ladder's deepest level. A cut-off above a
    /// ray's maximum tells us nothing - the ray reports the same depth at the same distance either way - so
    /// only cut-offs that actually reduce a ray's reported depth carry information. Gating on the ladder
    /// floor instead silently skipped every ray that stopped even one level short of it, which at a coarse
    /// deep resolution is a tenth of a millimetre and cost whole regions their knee.
    /// </summary>
    private void ResolveRampEndDepths(List<Point64> analysisPoints, List<PointRays> rays,
        List<(double, Paths64)> depthLadder, LayerRegion topLayerRegion, StabilityAnalysisSettings settings)
    {
        if (rays.Count == 0 || depthLadder.Count < 3)
            return;

        double fullDepth = depthLadder[0].Item1;
        if (fullDepth <= 0)
            return;

        // Anchor distance as reported against the full ladder, for every ray. The comparison is always against
        // this, never against a ray's own maximum: a ray that stops short of the ladder floor still shows the
        // flat profile of whatever body it is sitting on, and judging it by its own depth hid exactly that.
        var ownAnchor = new Dictionary<(int, double), double>();
        for (int p = 0; p < rays.Count; p++)
            foreach (var r in rays[p].Rays)
                if (r.MaxDepth > 0)
                    ownAnchor[(p, r.Orientation)] = r.AnchorDistance;
        if (ownAnchor.Count == 0)
            return;

        // Gate first: a ray is only worth searching if its profile is already vertical where it bottoms out.
        // Comparing its anchor against the level one step shallower than ITS OWN maximum answers that in one
        // cast per distinct maximum - and maxima cluster, so that is a handful for a whole point group. A ray
        // whose anchor moves there is still on its own taper and has no body under it at all; on a real part
        // that is the overwhelming majority, so this is what keeps the search off 96% of the rays.
        var maxLevelOf = new Dictionary<(int, double), int>();
        for (int p = 0; p < rays.Count; p++)
            foreach (var r in rays[p].Rays)
            {
                if (r.MaxDepth <= 0) continue;
                int lv = 0;
                while (lv < depthLadder.Count - 1 && depthLadder[lv].Item1 > r.MaxDepth + RampFlatToleranceMm)
                    lv++;
                maxLevelOf[(p, r.Orientation)] = lv;
            }

        var candidates = new HashSet<(int, double)>();
        foreach (var grp in maxLevelOf.GroupBy(kv => kv.Value))
        {
            int probeLevel = grp.Key + 1;
            if (probeLevel > depthLadder.Count - 2) continue;
            var pts = grp.Select(kv => kv.Key.Item1).Distinct().ToList();
            var moved = EvaluateCut(analysisPoints, pts, probeLevel, depthLadder, topLayerRegion, settings, ownAnchor);
            foreach (var kv in grp)
                if (!moved.ContainsKey(kv.Key))
                    candidates.Add(kv.Key);          // anchor did not move: a face, worth locating
        }
        if (candidates.Count == 0)
            return;

        // Bisect for the level where the rise resumed. "This cut-off reports a nearer anchor than the full
        // ladder did" is monotone in the cut-off index - false while the cut is still inside the body, true
        // once it drops below it - so a bracketed search lands on the exact level. A sweep at fixed fractions
        // of the depth cannot: whether it finds a knee at all depends on where its cut-offs happen to fall
        // relative to it, and two adjacent layers with the same geometry can land on opposite sides.
        int lastCut = depthLadder.Count - 2;
        var lo = new Dictionary<(int, double), int>();
        var hi = new Dictionary<(int, double), int>();

        var shallowest = EvaluateCut(analysisPoints, candidates.Select(k => k.Item1).Distinct().ToList(), lastCut,
            depthLadder, topLayerRegion, settings, ownAnchor);
        foreach (var key in shallowest.Keys)
            if (candidates.Contains(key))
            {
                lo[key] = 0;
                hi[key] = lastCut;
            }

        while (true)
        {
            var mids = new Dictionary<int, List<int>>();
            foreach (var key in hi.Keys)
            {
                if (hi[key] - lo[key] <= 1) continue;
                int mid = (lo[key] + hi[key]) / 2;
                if (!mids.TryGetValue(mid, out var pts)) mids[mid] = pts = new List<int>();
                if (!pts.Contains(key.Item1)) pts.Add(key.Item1);
            }
            if (mids.Count == 0) break;

            foreach (var kv in mids)
            {
                var res = EvaluateCut(analysisPoints, kv.Value, kv.Key, depthLadder, topLayerRegion, settings, ownAnchor);
                foreach (var key in hi.Keys.ToList())
                {
                    if (hi[key] - lo[key] <= 1 || (lo[key] + hi[key]) / 2 != kv.Key) continue;
                    if (res.ContainsKey(key)) hi[key] = kv.Key; else lo[key] = kv.Key;
                }
            }
        }

        // The comparison above is against the full ladder, which is what lets a ray be judged at all even when
        // it stops short of the ladder floor. But that also makes every cut-off above such a ray's own
        // maximum register as flat - the ray simply cannot reach them, so nothing moves - and the bisection
        // reads that empty stretch as a plateau. The flip it then finds is just the ray's own taper resuming
        // one level below its maximum, which every ray does whether or not a body is under it.
        //
        // So the ray's own depth comes back here, as an acceptance test rather than a gate: a real knee sits
        // many levels below it, a spurious one exactly one level below. Anything closer than a level and a
        // half is the artefact and the taper is left alone.
        for (int p = 0; p < rays.Count; p++)
            foreach (var r in rays[p].Rays)
            {
                if (!hi.TryGetValue((p, r.Orientation), out int lvl) || lvl < 1)
                    continue;
                double kneeDepth = depthLadder[lvl].Item1;
                double levelHere = depthLadder[lvl - 1].Item1 - kneeDepth;
                if (kneeDepth < r.MaxDepth - KneeMinLevelsBelowOwnDepth * levelHere)
                {
                    r.RampEndDepth = kneeDepth;
                    r.RampNextDepth = depthLadder[lvl - 1].Item1;
                }
            }
    }

    /// <summary>
    /// Casts the given points against the ladder truncated at <paramref name="cut"/> and returns the rays
    /// whose anchor comes in nearer than it did against the full ladder - i.e. those for which this cut-off
    /// has dropped below the body and is reading the feature's own taper again.
    /// </summary>
    private Dictionary<(int, double), double> EvaluateCut(List<Point64> analysisPoints, List<int> pointIndices,
        int cut, List<(double, Paths64)> depthLadder, LayerRegion topLayerRegion, StabilityAnalysisSettings settings,
        Dictionary<(int, double), double> ownAnchor)
    {
        var nearer = new Dictionary<(int, double), double>();
        if (cut <= 0 || pointIndices.Count == 0)
            return nearer;

        var ordered = pointIndices.OrderBy(i => i).ToList();
        var res = _rayCaster.CastRays(ordered.Select(i => analysisPoints[i]).ToList(),
            depthLadder.Skip(cut).ToList(), topLayerRegion, settings.MaxRayLengthMm, settings.RayCount);

        for (int q = 0; q < res.Count; q++)
            foreach (var r in res[q].Rays)
            {
                var key = (ordered[q], r.Orientation);
                if (r.MaxDepth > 0 && ownAnchor.TryGetValue(key, out double x0)
                    && r.AnchorDistance < x0 - RampFlatToleranceMm)
                    nearer[key] = r.MaxDepth;
            }
        return nearer;
    }

    /// <summary>A point of a region not joined to the build plate: flagged unsupported, -1 in place of a deflection.</summary>
    private SegmentStability CreateUnsupported(Point64 contourPoint, Point64 inwardNormal, int regionIndex, int pointIndex)
    {
        Point2D center = new Point2D() { X = contourPoint.X * Accuracy, Y = contourPoint.Y * Accuracy };
        return new SegmentStability(center, new StabilityValues(0, 0, 0, -1, 0, false, false, true), regionIndex, pointIndex)
            { InwardNormal = UnitNormal(inwardNormal) };
    }

    private SegmentStability CreateSegmentStability(Point64 contourPoint, Point64 inwardNormal, double deformation, double shortestDistanceToMid, double distanceToContour, double inwardDistanceToMid, int regionIndex,int pointIndex)
    {

        Point2D center = new Point2D() { X = contourPoint.X * Accuracy, Y = contourPoint.Y * Accuracy };

        StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0, deformation, inwardDistanceToMid, false, false, false);
        return new SegmentStability(center, stabilityValues,regionIndex,pointIndex) { InwardNormal = UnitNormal(inwardNormal) };
    }

    private static Point2D UnitNormal(Point64 normal)
    {
        double length = Math.Sqrt((double)normal.X * normal.X + (double)normal.Y * normal.Y);
        return length > 0 ? new Point2D(normal.X / length, normal.Y / length) : new Point2D(0, 0);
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
    /// <param name="contourPointsAndNormals">Sample points paired with their inward (into-material) unit normal.</param>
    /// <param name="offset">Inward offset in mm applied to every sample along its own normal.</param>
    /// <param name="spacing">Target distance in mm between successive samples.</param>
    /// <param name="cornerPointThresholdDeg">Interior angle in degrees below which a vertex is always sampled.</param>
    /// <param name="directionChangeThresholdDeg">
    /// Heading change in degrees, accumulated since the previous forced sample, that forces a new one.
    /// This is scale free: it bounds how far the contour can turn between samples regardless of how finely
    /// the turn is subdivided, so a small rounded feature gets roughly 360/threshold points around it.
    /// </param>
    private static void SampleContour(Path64 path, out List<(Point64, Point64)> contourPointsAndNormals,
        double offset, double spacing, double cornerPointThresholdDeg, double directionChangeThresholdDeg)
    {
        contourPointsAndNormals = new List<(Point64, Point64)>();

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
        contourPointsAndNormals.Capacity = samples.Count;
        int segment = 0;
        foreach (var (arcMm, forcedIndex) in samples)
        {
            while (segment < n - 1 && arcMm >= arcAtVertexMm[segment] + segmentLengthMm[segment])
                segment++;

            Point64 contourPoint, inwardNormal;
            if (forcedIndex >= 0)
            {
                contourPoint = forcedPoint[forcedIndex];
                inwardNormal = forcedNormal[forcedIndex];
            }
            else
            {
                double t = Math.Clamp((arcMm - arcAtVertexMm[segment]) / segmentLengthMm[segment], 0, 1);
                Point64 a = vertices[segment], b = vertices[(segment + 1) % n];
                contourPoint = new Point64(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
                inwardNormal = segmentNormal[segment];
            }

            contourPointsAndNormals.Add((contourPoint + new Point64(inwardNormal, offset), inwardNormal));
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





