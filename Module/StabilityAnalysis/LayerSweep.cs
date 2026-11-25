using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// The sweep up a part: the depth map built one layer after another, and every analysed layer analysed as the sweep
/// passes it, its points in parallel. The curved path field, the layers' own preparation and the map's next layers run
/// ahead on threads of their own.
/// </summary>
internal sealed class LayerSweep
{
    private PerformanceProfile Profile { get; }

    // Which layers get their points analysed - see StabilityAnalyser.AnalyseFromHeight.
    private double AnalyseFromHeight { get; }
    private double AnalyseToHeight { get; }
    private IReadOnlyList<(double From, double To)>? AnalyseHeights { get; }

    public LayerSweep(PerformanceProfile profile, double analyseFromHeight, double analyseToHeight,
        IReadOnlyList<(double From, double To)>? analyseHeights)
    {
        Profile = profile;
        AnalyseFromHeight = analyseFromHeight;
        AnalyseToHeight = analyseToHeight;
        AnalyseHeights = analyseHeights;
    }

    /// <summary>
    /// The analysis with the rays cast on a DepthMap - see LayerProbe. The map holds each cell's layer
    /// history, so it is built up one layer after another and every analysed layer is taken as the sweep
    /// passes it, its points in parallel. Of the graded levels only the two entries the fully stable check
    /// reads are built as polygons.
    /// </summary>
    public void Run(IReadOnlyList<PolylineLayer> layers, List<Paths64> clipperLayers, GradedLevels gradedLevels,
        List<int> analysedLayers, StabilityAnalysisSettings settings, LayerResult[] stabilityResults)
    {
        DepthMap map;
        using (Profile.Measure("depth map create"))
            map = DepthMap.Create(clipperLayers, settings.DepthMapCellSizeMm / StabilityAnalyser.MmPerClipperUnit);
        map.Profile = Profile;

        // Each raw layer's boundary on an edge grid, for the exact tests the layer probe makes - built when first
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
        // the layers whose points are analysed; every analysed layer still goes into the curved path field
        var allAnalysed = analysedLayers.Where(k => layers[k].Height <= AnalyseToHeight).ToList();
        analysedLayers = allAnalysed.Where(k => layers[k].Height >= AnalyseFromHeight).ToList();
        if (AnalyseHeights != null)
            analysedLayers = analysedLayers.Where(k => AnalyseHeights.Any(h => layers[k].Height >= h.From && layers[k].Height <= h.To)).ToList();
        int done = 0, reportEvery = Math.Max(1, analysedLayers.Count / 40);
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Console.WriteLine($"analysing {analysedLayers.Count} of {layers.Count} layers on a {map.Nx} x {map.Ny} depth grid " +
                          $"({map.Cell * StabilityAnalyser.MmPerClipperUnit:F3} mm cells), one layer at a time with its points in parallel");
        // The curved path field reads only the slices: it runs ahead of the analysis on its own, handing over each
        // analysed layer's distances. Its bottom moves were a third of the run while it kept step.
        var fieldLayers = new System.Collections.Concurrent.BlockingCollection<CurvedPathAnchorDistanceField.SavedField>(AnchorPathLayersAhead);
        using var stopField = new CancellationTokenSource();
        // The fields of the analysed layers down to probe depth below the newest, oldest first. A ray whose walk ends
        // below the top layer switches to the path from there, in the field of the layer at that height - taken
        // when that layer was the newest, so to probe depth below it rather than below the current top layer; see
        // FindSwitchOptionsOfNonDirectRays for how that is evened out. The current window's own distances, to probe
        // depth below the top layer, would mean keeping the field in step with the analysis instead of running ahead:
        // about a minute more on GMPPU, nearly doubling the run.
        var savedFieldsDownToProbeDepth = new List<CurvedPathAnchorDistanceField.SavedField>();
        var fieldAhead = StartCurvedPathField(layers, clipperLayers, allAnalysed, settings, fieldLayers, stopField.Token);

        // Each layer's own part of the analysis reads only the slices, not the map: its fully stable check level, its
        // contour points with the fully stable check, and its regions' edge grids. Prepared ahead, a batch of layers at
        // a time in parallel while the batch before is analysed. Building the check levels alone - intersections of
        // whole slices - was a quarter of the run on a large part, one layer after another.
        int batchSize = Environment.ProcessorCount;
        // The slice of the analysed layer before, or the layer below the first: what the new area of a layer is new
        // since.
        Paths64? AnalysedBefore(int layer)
        {
            int at = allAnalysed.BinarySearch(layer);
            return at > 0 ? clipperLayers[allAnalysed[at - 1]] : layer > 0 ? clipperLayers[layer - 1] : null;
        }
        Task<PreparedLayer[]> PrepareBatch(int start) => Task.Run(() =>
        {
            var prepared = new PreparedLayer[Math.Clamp(analysedLayers.Count - start, 0, batchSize)];
            Parallel.For(0, prepared.Length, b =>
            {
                long started = System.Diagnostics.Stopwatch.GetTimestamp();
                int layer = analysedLayers[start + b];
                prepared[b] = LayerPreparation.Prepare(clipperLayers[layer], gradedLevels.FullyStableCheckContour(layer, LayerPreparation.FullyStableCheckDepthMm),
                    settings.InteriorPoints ? AnalysedBefore(layer) : null);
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
                LayerProbe layerProbe;
                using (Profile.Measure("prepared layer wait + layer probe"))
                {
                    if (done > 0 && done % batchSize == 0)
                    {
                        preparedBatch = nextPreparedBatch;
                        nextPreparedBatch = PrepareBatch(done + batchSize);
                    }
                    prepared = preparedBatch.Result[done % batchSize];
                    var levels = gradedLevels.LevelsAt(i);
                    layerProbe = new LayerProbe(map, i, levels, gradedLevels.Slices(i), StabilityAnalyser.MmPerClipperUnit, LayerGrid);
                    layerProbe.UseRegionEdgeGrids(prepared.RegionGrids);
                }
                using (Profile.Measure("anchor path field wait"))
                    TakeSavedFieldsUpTo(layers[i].Height, fieldLayers, fieldAhead, savedFieldsDownToProbeDepth, settings);
                int nextAnalysed = done + 1 < analysedLayers.Count ? analysedLayers[done + 1] : i;
                stabilityResults[i] = AnalysePreparedLayer(prepared, settings, layerProbe, savedFieldsDownToProbeDepth,
                    beforePoints: () => mappedAhead = Task.Run(() => MapUpTo(nextAnalysed)));
                int windowBottom = Math.Min(gradedLevels.Slices(i).Min(level => level.layer), gradedLevels.LevelsAt(i).Min(level => level.birthLayer));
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

    // The curved path field, run ahead of the analysis on a thread of its own: it adds every analysed layer and hands
    // over that layer's saved field.
    private Task StartCurvedPathField(IReadOnlyList<PolylineLayer> layers, List<Paths64> clipperLayers, List<int> allAnalysed,
        StabilityAnalysisSettings settings, System.Collections.Concurrent.BlockingCollection<CurvedPathAnchorDistanceField.SavedField> fieldLayers,
        CancellationToken stop)
    {
        var field = CreateCurvedPathField(clipperLayers, settings);
        field.Profile = Profile;
        return Task.Run(() =>
        {
            try
            {
                foreach (int i in allAnalysed)
                {
                    using (Profile.Measure("anchor path field add (ahead)"))
                        field.Add(clipperLayers[i], layers[i].Height);
                    fieldLayers.Add(field.SaveNewestLayer(), stop);
                }
            }
            catch (OperationCanceledException) when (stop.IsCancellationRequested)
            {
            }
            finally
            {
                fieldLayers.CompleteAdding();
            }
        });
    }

    // The saved fields of the analysed layers left out, up to the one at height; kept down to the last one at or below
    // probe depth under the newest.
    private static void TakeSavedFieldsUpTo(double height,
        System.Collections.Concurrent.BlockingCollection<CurvedPathAnchorDistanceField.SavedField> fieldLayers, Task fieldAhead,
        List<CurvedPathAnchorDistanceField.SavedField> savedFieldsDownToProbeDepth, StabilityAnalysisSettings settings)
    {
        do
        {
            if (!fieldLayers.TryTake(out var newest, Timeout.Infinite))
            {
                fieldAhead.Wait(); // throws what stopped it
                throw new InvalidOperationException("The anchor path field stopped short of the analysed layers.");
            }
            savedFieldsDownToProbeDepth.Add(newest);
            while (savedFieldsDownToProbeDepth.Count > 1 && savedFieldsDownToProbeDepth[1].Height <= newest.Height - settings.MaxProbeDepthMm)
                savedFieldsDownToProbeDepth.RemoveAt(0);
        } while (savedFieldsDownToProbeDepth[^1].Height < height);
    }

    // Phases 2 and 3 of a layer's analysis, once the map has reached the layer.
    private LayerResult AnalysePreparedLayer(PreparedLayer prepared, StabilityAnalysisSettings settings,
        LayerProbe layerProbe, IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> savedFields, Action? beforePoints = null)
    {
        var phase1 = Profile.Measure("phase 1: plate check, partitions");
        var perRegion = prepared.PerRegion;
        CantileverModel cantileverModel = new CantileverModel();

        // Nothing joins a region to the build plate yet - an island printed in mid-air - so a deflection means
        // nothing for it. The depth map follows every layer up from the plate.
        foreach (var (topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints, _) in perRegion)
            if (!layerProbe.RegionReachesPlate(topLayerRegion.Index))
            {
                for (int i = 0; i < contourPoints.Count; i++)
                    stabilityRegionValues[i] = PointResult.Unsupported(contourPoints[i].Point, contourPoints[i].InwardNormal, topLayerRegion.Index, i);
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
        //      which tend to share a DeepestBeforeLayerExit and similar workload - evenly across partitions.
        var workItems = new List<(int regionIndex, List<AnalysisPoint> points)>();
        foreach (var (regionIndex, entry) in perRegion.Select((e, ix) => (ix, e)))
        {
            int count = entry.AnalysisPoints.Count;
            if (count == 0)
                continue;

            int partitionCount = Math.Clamp(count / PointsPerPartition, 1, Environment.ProcessorCount);
            if (partitionCount == 1)
            {
                workItems.Add((regionIndex, entry.AnalysisPoints));
                continue;
            }

            var partitions = new List<AnalysisPoint>[partitionCount];
            for (int p = 0; p < partitionCount; p++)
                partitions[p] = new List<AnalysisPoint>(count / partitionCount + 1);
            for (int k = 0; k < count; k++)
                partitions[k % partitionCount].Add(entry.AnalysisPoints[k]);

            foreach (var partition in partitions)
                workItems.Add((regionIndex, partition));
        }

        // Longest-first so big partitions start early and short ones fill the tail, rather than a long
        // partition being picked up last and leaving every other core idle while it finishes.
        workItems.Sort((a, b) => b.points.Count.CompareTo(a.points.Count));
        phase1.Dispose();

        void RunWorkItem((int regionIndex, List<AnalysisPoint> points) item)
        {
            var entry = perRegion[item.regionIndex];
            new PointBatchAnalysis(item.points, entry.ContourPoints, entry.Region, settings, cantileverModel, layerProbe, savedFields, Profile)
                .Run(entry.Values);
            // where the structure under the point is too thin to place the analysis point in, the result says so
            foreach (var (_, i) in item.points)
                if (entry.TooThin[i] && entry.Values[i] is { } v)
                {
                    var st = v.Stability;
                    entry.Values[i] = new PointResult(v.Center, new PointValues(st.DistanceToAnchor, st.DistanceToContour,
                        st.OriginRank, st.ZDeformation, st.InwardDistanceToAnchor, st.FullyStablePoint, true, st.Unsupported),
                        v.RegionIndex, v.PointIndex) { InwardNormal = v.InwardNormal };
                }
        }

        // what reads the map other than its cells is done
        beforePoints?.Invoke();

        using (Profile.Measure("phase 2: points"))
            Parallel.ForEach(workItems, RunWorkItem);

        // ---- Phase 3: concatenate in region order (matches the original sequential region iteration). ----
        List<PointResult> stabilityValues = new List<PointResult>();
        foreach (var entry in perRegion)
            stabilityValues.AddRange(entry.Values);

        return new LayerResult(stabilityValues.ToList());
    }

    // How many analysed layers the curved path field may run ahead of the analysis: each one held is a copy of a
    // layer's distances.
    private const int AnchorPathLayersAhead = 64;

    // Analysis points per parallel work item; see the Phase 2 comment for the batching/parallelism tradeoff.
    // Tuned by sweeping the full 208-layer benchmark; on GMPPU smaller partitions gained 1% for a quarter more
    // work, more calls each paying the batch's own costs.
    private const int PointsPerPartition = 4;

    // The curved path field over the whole build, its window's bottom moving in the graded levels' own step at the
    // probe depth - see CurvedPathAnchorDistanceField.
    private static CurvedPathAnchorDistanceField CreateCurvedPathField(List<Paths64> clipperLayers, StabilityAnalysisSettings settings)
    {
        var (minX, minY, maxX, maxY) = DepthMap.Bounds(clipperLayers);
        double bottomStep = StabilityAnalyser.LevelGrading[^1].step;
        foreach (var (depth, step) in StabilityAnalyser.LevelGrading)
            if (settings.MaxProbeDepthMm <= depth)
            {
                bottomStep = step;
                break;
            }
        return new CurvedPathAnchorDistanceField(minX * StabilityAnalyser.MmPerClipperUnit, minY * StabilityAnalyser.MmPerClipperUnit, maxX * StabilityAnalyser.MmPerClipperUnit, maxY * StabilityAnalyser.MmPerClipperUnit, settings.CurvedPathFieldCellSizeMm,
            StabilityAnalyser.MmPerClipperUnit, settings.MaxProbeDepthMm, bottomStep);
    }

    private static string FormatDuration(double seconds)
    {
        var t = TimeSpan.FromSeconds(seconds);
        return t.TotalHours >= 1 ? $"{(int)t.TotalHours}h{t.Minutes:00}m" : $"{t.Minutes:00}:{t.Seconds:00}";
    }
}
