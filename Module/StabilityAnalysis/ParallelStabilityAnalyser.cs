using Clipper2ZLib;
using StabilityAnalysis;

public partial class ParallelStabilityAnalyser
{
    public static readonly double Accuracy = 0.001;

    // Contour sampling for analysis points. The spacing is the coarseness knob; the corner threshold is what
    // makes coarsening safe, since sharp vertices stay in the sample set at any spacing.
    internal const double AnalysisPointSpacingMm = 1;

    // The depth ladder's spacing: down to each depth, its levels this far apart.
    internal static readonly (double depth, double step)[] LadderResolution = { (1.0, 0.1), (2.0, 0.2), (6.0, 0.3), (100.0, 0.5) };
    private const double CornerPointThresholdDeg = 135;
    private const double DirectionChangeThresholdDeg = 45;
    // Depth spacing of the slices probed when checking whether a ray connects downwards to its anchor.
    // Finer costs more Clipper passes; coarser risks breaking the contact chain on a steeply tilted thin
    // wall, where the wall shifts sideways by more than its own thickness between probed slices.
    private const double ConnectivityLayerDistanceMm = 0.1;

    // A contour point needs no stability analysis at all when the material below it falls away no steeper
    // than this angle, measured from horizontal - the classic self-supporting limit. The probe depth only
    // selects which tracked layer the angle is measured against; the criterion itself is the angle, so it
    // does not shift when the layer height changes which depths the tracker happens to hold.
    private const double FullyStableWallAngleDeg = 45;
    private const double FullyStableProbeDepthMm = 0.2;

    // Contour segments shorter than this are merged away before sampling. Coordinates are quantised to 1um,
    // so anything at that scale carries no reliable direction.
    private const double MinContourSegmentLengthMm = 0.005;

    /// <summary>Where the run spends its time, stage by stage - see PerformanceProfile.</summary>
    public PerformanceProfile Profile { get; } = new();

    /// <summary>
    /// Only the analysed layers from this height up to AnalyseToHeight get their points analysed, mm. Those below are
    /// still taken into the depth map and the anchor path field, and the layers above still place their grids, so the
    /// results are those of the whole run - for a quick look at a few layers of a large part. The others are left
    /// null and not exported.
    /// </summary>
    public double AnalyseFromHeight { get; set; } = double.NegativeInfinity;

    /// <summary>The highest layer analysed, mm - see AnalyseFromHeight. Nothing above it is mapped.</summary>
    public double AnalyseToHeight { get; set; } = double.PositiveInfinity;

    /// <summary>
    /// Where set, only the analysed layers within one of these heights, mm, ends included, get their points analysed -
    /// as AnalyseFromHeight, but several stretches of a part in one run; within AnalyseFromHeight and AnalyseToHeight.
    /// The layers between still go into the depth map and the anchor path field, so the results are those of the whole
    /// run. Null, the default, for every analysed layer.
    /// </summary>
    public IReadOnlyList<(double From, double To)>? AnalyseHeights { get; set; }

    public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisSettings settings, string folder)
    {

        List<Paths64> ClipperLayers = layers.Select(CreateClipperPaths).ToList();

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

        AnalyseOnDepthGrid(layers, ClipperLayers, ladderBuilder, analysedLayers, settings, stabilityResults);
        Console.WriteLine($"writing {allLayersFile} ...");
        using (Profile.Measure("point cloud export"))
        {
            ParaViewExporter exporter = new ParaViewExporter();
            foreach (int i in analysedLayers.Where(k => stabilityResults[k] != null))
                exporter.ExportToCSV(stabilityResults[i], allLayersFile, layers[i].Height, i);
        }
        return stabilityResults.ToList();
    }

    /// <summary>
    /// The analysis with the rays cast on a DepthMap - see GridRayCaster. The map holds each cell's layer
    /// history, so it is built up one layer after another and every analysed layer is taken as the sweep
    /// passes it, its points in parallel. Of the depth ladder only the two entries the fully stable check
    /// reads are built as polygons.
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
        // the layers whose points are analysed; every analysed layer still goes into the anchor path field
        var allAnalysed = analysedLayers.Where(k => layers[k].Height <= AnalyseToHeight).ToList();
        analysedLayers = allAnalysed.Where(k => layers[k].Height >= AnalyseFromHeight).ToList();
        if (AnalyseHeights != null)
            analysedLayers = analysedLayers.Where(k => AnalyseHeights.Any(h => layers[k].Height >= h.From && layers[k].Height <= h.To)).ToList();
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
                    foreach (int i in allAnalysed)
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
        // The slice of the analysed layer before, or the layer below the first: what the new area of a layer is new since.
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
                prepared[b] = PrepareLayer(ladderBuilder.BuildProbeLevels(layer, FullyStableProbeDepthMm),
                    settings.InteriorPoints ? AnalysedBefore(layer) : null, settings.ThinWallStableProbe);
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
                        do // the fields of the layers left out, up to this one's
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
                        } while (savedFields[^1].Height < layers[i].Height);
                var anchorPaths = fieldAhead != null ? savedFields : null;
                int nextAnalysed = done + 1 < analysedLayers.Count ? analysedLayers[done + 1] : i;
                stabilityResults[i] = AnalysePreparedLayer(prepared, settings, grid, anchorPaths,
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

    /// <summary>
    /// What a layer's analysis needs from the layer alone, before the map is read: per region its contour points,
    /// which of them are fully stable, and the analysis points of the rest; and the edge grid of every region with
    /// points to analyse, for the grid caster.
    /// </summary>
    private sealed class PreparedLayer
    {
        public readonly List<(LayerRegion region,
                              List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
                              SegmentStability[] values,
                              List<(Point64 analysisPoint, int contourPointIndex)> analysisPoints,
                              bool[] tooThin)> PerRegion = new();
        public readonly Dictionary<int, EdgeGrid> RegionGrids = new();
    }

    // Phase 1 of a layer's analysis: everything that reads only the layer's own depth ladder - and, with interior
    // points, the slice of the analysed layer before.
    private PreparedLayer PrepareLayer(List<(double, Paths64)> depthLadder, Paths64? analysedBefore = null, bool thinWallStableProbe = false)
    {
        var topLayerRegions = LayerRegion.CreateConnectionRegions(depthLadder.Last().Item2);

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var prepared = new PreparedLayer();
        var perRegion = prepared.PerRegion;
        var interiorPoints = analysedBefore != null
            ? InteriorPointsByRegion(depthLadder.Last().Item2, topLayerRegions, analysedBefore) : null;
        foreach (LayerRegion topLayerRegion in topLayerRegions)
        {
            //Compute contour points and inner normal at those points
            List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints =
                new List<(Point64 contourPoint, Point64 inwardNormal)>();
            foreach (var path in topLayerRegion.ContourAndHoles)
            {
                //sample the whole contour at a fixed spacing, keeping every sharp corner
                SampleContour(path, out var contourSamples, AnalysisPointSpacingMm, CornerPointThresholdDeg, DirectionChangeThresholdDeg);
                contourPoints.AddRange(contourSamples);
            }
            // after the contour's own: the points inside it, where its area is new - see InteriorPointsByRegion
            int contourCount = contourPoints.Count;
            if (interiorPoints != null && interiorPoints.TryGetValue(topLayerRegion.Index, out var inside))
                contourPoints.AddRange(inside);

            SegmentStability[] stabilityRegionValues = new SegmentStability[contourPoints.Count];

            //preliminary per-point check: points that are already fully stable get resolved directly; everything
            //else is collected (with its original contour point index) so the ray casts can be batched across the set.
            var analysisPoints = new List<(Point64 analysisPoint, int contourPointIndex)>();
            var tooThin = new bool[contourPoints.Count];
            for (int i = 0; i < contourPoints.Count; i++)
            {
                var (contourPoint, inwardNormal) = contourPoints[i];
                if (i >= contourCount)
                {
                    analysisPoints.Add((contourPoint, i)); // analysed where it lies: no wall under it to stand on
                    continue;
                }
                var analysisPoint = PlaceAnalysisPoint(contourPoint, inwardNormal, depthLadder, topLayerRegion, 0.3, FullyStableProbeDepthMm, FullyStableWallAngleDeg, out bool fullyStablePoint, out bool structureTooThin, thinWallStableProbe);
                tooThin[i] = structureTooThin;
                if (fullyStablePoint)
                {
                    // at its contour point, as every analysed point is, and marked: a wall steep enough to hold itself
                    stabilityRegionValues[i] = CreateSegmentStability(contourPoint, inwardNormal, 0, 0, topLayerRegion.Index, i, fullyStable: true);
                }
                else
                {
                    analysisPoints.Add((analysisPoint, i));
                }
            }

            if (analysisPoints.Count > 0)
                prepared.RegionGrids[topLayerRegion.Index] = new EdgeGrid(topLayerRegion.ContourAndHoles);
            perRegion.Add((topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints, tooThin));
        }
        return prepared;
    }

    // Phases 2 and 3 of a layer's analysis, once the map has reached the layer.
    private LayerStabilityAnalysisResult AnalysePreparedLayer(PreparedLayer prepared, StabilityAnalysisSettings settings,
        GridRayCaster grid, IReadOnlyList<AnchorPathField.LayerDistances>? anchorPaths, Action? beforePoints = null)
    {
        var phase1 = Profile.Measure("phase 1: plate check, partitions");
        var perRegion = prepared.PerRegion;
        RayCantileverAnalyser analyser = new RayCantileverAnalyser();

        // Nothing joins a region to the build plate yet - an island printed in mid-air - so a deflection means
        // nothing for it. The depth map follows every layer up from the plate.
        foreach (var (topLayerRegion, contourPoints, stabilityRegionValues, analysisPoints, _) in perRegion)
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
            ProcessAnalysisPoints(item.points, entry.contourPoints, entry.region, settings, analyser, entry.values, grid, anchorPaths);
            // where the structure under the point is too thin to place the analysis point in, the result says so
            foreach (var (_, i) in item.points)
                if (entry.tooThin[i] && entry.values[i] is { } v)
                {
                    var st = v.Stability;
                    entry.values[i] = new SegmentStability(v.Center, new StabilityValues(st.DistanceToAnchor, st.DistanceToContour,
                        st.OriginRank, st.ZDeformation, st.InwardDistanceToAnchor, st.FullyStablePoint, true, st.Unsupported),
                        v.RegionIndex, v.PointIndex) { InwardNormal = v.InwardNormal };
                }
        }

        // what reads the map other than its cells is done
        beforePoints?.Invoke();

        using (Profile.Measure("phase 2: points"))
            Parallel.ForEach(workItems, RunWorkItem);

        // ---- Phase 3: concatenate in region order (matches the original sequential region iteration). ----
        List<SegmentStability> stabilityValues = new List<SegmentStability>();
        foreach (var entry in perRegion)
            stabilityValues.AddRange(entry.values);

        return new LayerStabilityAnalysisResult(stabilityValues.ToList());
    }

    // How many analysed layers the anchor path field may run ahead of the analysis: each one held is a copy of a
    // layer's distances.
    private const int AnchorPathLayersAhead = 64;

    /// <summary>
    /// One choice of a point between switches that exclude each other: a ray short of probe depth left out (Default
    /// null) or completed to one of the supports it can switch to, or a direct ray (Default) on its own connection or
    /// switched to one of the supports it crosses. Every valid support is an option; which one, if any, is up to the
    /// deflection it leaves - see SwitchesByDeflection. A Required ray short of probe depth is not left out, only its
    /// support is chosen - see SwitchAiming.Aim.
    /// </summary>
    private sealed record SwitchGroup(Ray? Default, List<Ray> Options, bool Required = false);

    /// <summary>
    /// The switches a point takes, chosen by the deflection they leave rather than each on its own tip stiffness: two
    /// connections that are weak each, to supports on either side, hold the point's tilt together and are taken
    /// together. Every group's options are the valid supports of its ray, so there is no other preference before -
    /// not the shortest path, not the stiffest. All unfactorized: the factors scale a cantilever's curl and anchor
    /// rotation, not its stiffness; on a straight edge they are about 1, and only the chosen rays are factorized after.
    /// Each cantilever only adds its share to the point's system, so a set of choices costs a sum and one solve. From
    /// each group on its option that alone - every other group on its default - leaves the lowest deflection, and from
    /// every group on its default, each step makes the one change that lowers the deflection most, until none does;
    /// the lower of the two ends wins. Starting with every group switched, two switches that only hold the point
    /// together - to supports on either side - stay together. A Required group never takes its default, and starts the
    /// descent from defaults on its best option alone. Returns each group's choice: 0 its default, j its option j - 1.
    /// </summary>
    /// <param name="assemble">The point's rays for a set of choices, in the order the deflection sums them.</param>
    private static int[] SwitchesByDeflection(IReadOnlyList<SwitchGroup> groups, Func<int[], IEnumerable<Ray>> assemble,
        Func<FactorizedRay, (double[] stiffness, double[] load)> contribution)
    {
        var chosen = new int[groups.Count];
        if (groups.All(g => g.Options.Count == 0))
            return chosen;
        var shares = new Dictionary<Ray, (double[] stiffness, double[] load)>(ReferenceEqualityComparer.Instance);
        double Deflection(int[] choice)
        {
            var k = new double[6];
            var f = new double[3];
            bool any = false;
            foreach (var ray in assemble(choice))
            {
                if (!shares.TryGetValue(ray, out var share))
                    shares[ray] = share = contribution(new FactorizedRay(ray, 1));
                any = true;
                for (int m = 0; m < 6; m++) k[m] += share.stiffness[m];
                for (int m = 0; m < 3; m++) f[m] += share.load[m];
            }
            double w = any ? RayCantileverAnalyser.Solve3x3Symmetric(k, f) : double.NaN;
            return double.IsFinite(w) ? w : double.PositiveInfinity;
        }
        (int[] choice, double deflection) Descend(int[] choice)
        {
            double current = Deflection(choice);
            while (true)
            {
                int bestGroup = -1, bestOption = 0;
                double best = current;
                for (int g = 0; g < groups.Count; g++)
                {
                    int was = choice[g];
                    for (int j = 0; j <= groups[g].Options.Count; j++)
                    {
                        if (j == was || (j == 0 && groups[g].Required))
                            continue;
                        choice[g] = j;
                        double w = Deflection(choice);
                        if (w < best - 1e-12)
                            (bestGroup, bestOption, best) = (g, j, w);
                    }
                    choice[g] = was;
                }
                if (bestGroup < 0)
                    return (choice, current);
                choice[bestGroup] = bestOption;
                current = best;
            }
        }
        var switchedStart = new int[groups.Count];
        for (int g = 0; g < groups.Count; g++)
        {
            double best = double.PositiveInfinity;
            for (int j = 1; j <= groups[g].Options.Count; j++)
            {
                chosen[g] = j;
                double w = Deflection(chosen);
                if (switchedStart[g] == 0 || w < best - 1e-12)
                    (switchedStart[g], best) = (j, w);
            }
            chosen[g] = 0;
        }
        var fromSwitched = Descend(switchedStart.ToArray());
        // a group that has to be completed starts on its own best support, as it does from switched
        var fromDefaults = Descend(groups.Select((group, g) => group.Required ? switchedStart[g] : 0).ToArray());
        return fromSwitched.deflection <= fromDefaults.deflection ? fromSwitched.choice : fromDefaults.choice;
    }

    /// <summary>
    /// Adds the distances where a ray's candidate rays cross a support to its own switch candidates, each with the
    /// ray's own depth there - but only one per support: a distance within a cell of the anchor path field of one
    /// already there is the same support, seen by the ray itself or a neighbouring candidate ray, and is evaluated once.
    /// </summary>
    private static void AddSectorCandidates(List<(double distance, double depth)> candidates, List<double> distances,
        Func<double, double> depthAt, double cellMm)
    {
        foreach (double at in distances)
            if (!candidates.Exists(c => Math.Abs(c.distance - at) <= cellMm))
                candidates.Add((at, depthAt(at)));
    }

    // Analysis points per parallel work item; see the Phase 2 comment for the batching/parallelism tradeoff.
    // Tuned by sweeping the full 208-layer benchmark; on GMPPU smaller partitions gained 1% for a quarter more
    // work, more calls each paying the batch's own costs.
    private const int PointsPerPartition = 4;

    // Steps 2-5 of ComputeSegmentedSpiderCantileverStabilityForLayer for one group of analysis points:
    // batched local-cantilever ray casts, filtering to the rays reaching each point's own max rank, batched
    // factorization, then deflection + stability per point written back into stabilityRegionValues (safe to
    // call concurrently for disjoint point groups, since each point's contourPointIndex is unique within a region).
    private void ProcessAnalysisPoints(List<(Point64 analysisPoint, int contourPointIndex)> points, List<(Point64 contourPoint, Point64 inwardNormal)> contourPoints,
        LayerRegion topLayerRegion, StabilityAnalysisSettings settings, RayCantileverAnalyser analyser,
        SegmentStability[] stabilityRegionValues, GridRayCaster grid, IReadOnlyList<AnchorPathField.LayerDistances>? anchorPaths)
    {
        if (points.Count == 0)
            return;

        long time = System.Diagnostics.Stopwatch.GetTimestamp();
        void Lap(string stage)
        {
            Profile.AddThreadTime(stage, time);
            time = System.Diagnostics.Stopwatch.GetTimestamp();
        }
        var analysisPointList = points.Select(t => t.analysisPoint).ToList();
        var pointRays = grid.CastRays(analysisPointList, topLayerRegion, settings.RayCount);
        // Cap the lever here, before the factorization or the cantilever model look at these rays, so all
        // three agree on where the cantilever ends.
        foreach (var result in pointRays)
            foreach (var ray in result.Rays)
                ray.CappedAnchorDistance = Math.Min(ray.AnchorDistance, settings.AnchorDistanceCapMm);

        Lap("  cast rays");
        grid.ResolveRampEndDepths(pointRays);

        // Rays on a thin tilted wall pivot where the wall reaches its base, not at the wall's inner face. The
        // walk also tells how deep each ray really reaches, which picks the spider below; and where it runs on
        // past the point's own contour in the ray's direction, the cantilever only curls out to there.
        Lap("  ramp ends");
        var contourPaths = new List<Path64>(points.Count);
        for (int k = 0; k < points.Count; k++)
        {
            var (contourPoint, inwardNormal) = contourPoints[points[k].contourPointIndex];
            // a point inside the contour, with no inward normal, has the region's outer contour round it
            contourPaths.Add(inwardNormal == default ? topLayerRegion.ContourAndHoles[0]
                : RayGeometry.PathContaining(contourPoint, topLayerRegion.ContourAndHoles));
        }
        grid.WalkDownTiltedWalls(pointRays, contourPaths, ConnectivityLayerDistanceMm);

        // Where each ray short of probe depth can switch to an anchor path, with the walks done: each switch is a copy
        // of the ray, a cantilever out to where it switches and on along its path. It curls as far as its own
        // unidirectional walk would have let it - see WalkTrace.Finish - or out to its exit where it did not walk.
        Lap("  walk");
        var switches = anchorPaths != null ? FindAnchorPathSwitches(pointRays, grid, anchorPaths, settings) : null;
        var contourBounds = RayGeometry.ContourBounds(pointRays, contourPaths, Accuracy);
        double ContourBound(int k, double orientation) => contourPaths[k] == null ? 0 : contourBounds(k, orientation);
        var hullExits = RayGeometry.HullExits(contourPaths, Accuracy);
        double HullExit(int k, Point64 from, double orientation) => contourPaths[k] == null ? 0 : hullExits(k, from, orientation);
        var completions = new Dictionary<Ray, List<Ray>>[pointRays.Count];
        var switched = new HashSet<Ray>();
        for (int k = 0; k < pointRays.Count; k++)
        {
            completions[k] = new Dictionary<Ray, List<Ray>>(ReferenceEqualityComparer.Instance);
            foreach (var (ray, options) in switches?[k] ?? new())
                completions[k][ray] = options.Select(w =>
                {
                    var completed = ray.Copy();
                    SwitchToAnchorPath(completed, w.at, w.depth, w.path, grid.DeepestLevelDepth, ContourBound(k, ray.Orientation));
                    AimAtPathAnchor(completed, pointRays[k].AnalysisPoint, ray.Orientation, w.at, w.field, settings.AnchorPathCellMm);
                    switched.Add(completed);
                    return completed;
                }).ToList();
            // Nothing reaches probe depth, and nothing is completed: the point itself completed by its own anchor path -
            // see CompleteFromPoint.
            if (anchorPaths != null && completions[k].Count == 0 && CompleteFromPoint(pointRays[k], grid, anchorPaths[^1], settings,
                    o => ContourBound(k, o)) is var (own, fromPoint))
            {
                completions[k][own] = new List<Ray> { fromPoint };
                switched.Add(fromPoint);
            }
        }

        // The spider: the rays reaching the deepest any ray of the point reaches, in the top layer or down a
        // wall - probe depth wherever a ray can switch, which a switched ray reaches.
        Lap("  anchor path switches");
        var spider = new List<PointRays>(pointRays.Count);
        for (int k = 0; k < pointRays.Count; k++)
        {
            var result = pointRays[k];
            double deepest = result.Rays.Count > 0 ? result.Rays.Max(r => r.ReachedDepth) : result.StableDepth;
            if (completions[k].Count > 0)
                deepest = Math.Max(deepest, grid.DeepestLevelDepth);
            var cantileverRays = result.Rays.Where(r => r.ReachedDepth >= deepest - 1e-9);
            spider.Add(new PointRays(cantileverRays.ToList(), result.AnalysisPoint, result.StableDepth));
        }

        // Where the depth under a cantilever falls back before its anchor - over a support or a rib under it - and
        // then its depth profile between tip and anchor, where the underside is curved rather than flat.
        grid.FindDepthFalls(spider, switched);
        grid.SampleDepthProfiles(spider);
        grid.SampleDepthProfiles(completions.Select((c, k) => new PointRays(c.Values.SelectMany(o => o).ToList(),
            pointRays[k].AnalysisPoint, pointRays[k].StableDepth)).ToList());

        // The switches chosen by the deflection they leave, on the cantilevers unfactorized: only the chosen are
        // factorized after. Each is aimed at its path anchor first, where its path runs on down a shell.
        if (anchorPaths != null)
        {
            var aiming = new SwitchAiming(grid, anchorPaths, topLayerRegion, settings);
            for (int k = 0; k < spider.Count; k++)
            {
                var (contourPoint, _) = contourPoints[points[k].contourPointIndex];
                double offset = Math.Sqrt(Clipper.DistanceSqr(points[k].analysisPoint, contourPoint)) * Accuracy;
                var point = spider[k];
                var direct = SwitchDirectRays(point, grid, anchorPaths[^1], settings, o => ContourBound(k, o));
                (double[] stiffness, double[] load) Contribution(FactorizedRay r) =>
                    analyser.Contribution(r, settings, point.StableDepth, offset, points[k].analysisPoint, contourPoint);

                // the completions in the order of the point's rays, then the direct rays' switches; with completions,
                // the spider so far holds only the direct rays
                var groups = new List<SwitchGroup>();
                var groupOf = new Dictionary<Ray, int>(ReferenceEqualityComparer.Instance);
                foreach (var ray in pointRays[k].Rays)
                    if (completions[k].TryGetValue(ray, out var options))
                    {
                        groupOf[ray] = groups.Count;
                        groups.Add(new SwitchGroup(null, options));
                    }
                foreach (var (index, options) in direct)
                {
                    groupOf[point.Rays[index]] = groups.Count;
                    groups.Add(new SwitchGroup(point.Rays[index], options));
                }
                Ray CastAt(double angle)
                {
                    var cast = grid.CastRay(point.AnalysisPoint, angle, topLayerRegion);
                    cast.CappedAnchorDistance = Math.Min(cast.AnchorDistance, settings.AnchorDistanceCapMm);
                    var single = new List<PointRays> { new(new List<Ray> { cast }, point.AnalysisPoint, point.StableDepth) };
                    grid.ResolveRampEndDepths(single);
                    grid.WalkDownTiltedWalls(single, new List<Path64> { contourPaths[k] }, ConnectivityLayerDistanceMm);
                    return cast;
                }
                groups = aiming.Aim(groups, groupOf, pointRays[k].Rays, point, o => ContourBound(k, o), Contribution,
                    r => ReadCompletionFromSwitch(r, grid, settings, (from, o) => HullExit(k, from, o)), CastAt);
                var inSpider = new HashSet<Ray>(point.Rays, ReferenceEqualityComparer.Instance);

                // a switched direct ray's switch comes after the point's own rays, as its alternative did before
                IEnumerable<Ray> Assemble(int[] choice)
                {
                    foreach (var ray in pointRays[k].Rays)
                    {
                        if (!groupOf.TryGetValue(ray, out int g))
                        {
                            if (inSpider.Contains(ray))
                                yield return ray;
                        }
                        else if (choice[g] == 0)
                        {
                            if (groups[g].Default != null)
                                yield return ray;
                        }
                        else if (groups[g].Default == null)
                            yield return groups[g].Options[choice[g] - 1];
                    }
                    for (int g = 0; g < groups.Count; g++)
                        if (groups[g].Default != null && choice[g] > 0)
                            yield return groups[g].Options[choice[g] - 1];
                }

                var chosen = SwitchesByDeflection(groups, Assemble, Contribution);
                spider[k] = new PointRays(Assemble(chosen).ToList(), point.AnalysisPoint, point.StableDepth);
                foreach (var ray in spider[k].Rays)
                    ReadCompletionFromSwitch(ray, grid, settings, (from, o) => HullExit(k, from, o));

                // the point's own anchor path where the connections chosen are all much longer - see OwnPathConnection
                if (spider[k].Rays.Count > 0
                    && CompleteFromPoint(pointRays[k], grid, anchorPaths[^1], settings, o => ContourBound(k, o), always: true) is var (own, fromPoint)
                    && spider[k].Rays.Min(ConnectionLength) > settings.OwnPathConnectionFactor * anchorPaths[^1].DistanceNear(
                        point.AnalysisPoint.X * Accuracy, point.AnalysisPoint.Y * Accuracy)
                    && !OwnPathLeavesRegion(point.AnalysisPoint, anchorPaths, grid, topLayerRegion, fromPoint))
                {
                    grid.SampleDepthProfiles(new List<PointRays> { new(new List<Ray> { fromPoint }, point.AnalysisPoint, point.StableDepth) });
                    var single = aiming.Aim(new List<SwitchGroup> { new(null, new List<Ray> { fromPoint }) },
                        new Dictionary<Ray, int>(ReferenceEqualityComparer.Instance) { [own] = 0 }, pointRays[k].Rays,
                        new PointRays(new List<Ray>(), point.AnalysisPoint, point.StableDepth), o => ContourBound(k, o), Contribution,
                        r => ReadCompletionFromSwitch(r, grid, settings, (from, o) => HullExit(k, from, o)), CastAt);
                    if (single.Count > 0 && single[0].Options.Count > 0)
                    {
                        var added = single[0].Options[0];
                        ReadCompletionFromSwitch(added, grid, settings, (from, o) => HullExit(k, from, o));
                        spider[k] = new PointRays(spider[k].Rays.Append(added).ToList(), point.AnalysisPoint, point.StableDepth);
                    }
                }
            }
        }

        Lap("  spider + depth profiles");
        var edgePoints = points.Select(p => contourPoints[p.contourPointIndex].contourPoint).ToList();
        var factorizedPointRays = grid.Factorize(spider, topLayerRegion, settings.RayCount, edgePoints);

        Lap("  factorize");
        for (int k = 0; k < points.Count; k++)
        {
            var (analysisPoint, i) = points[k];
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
            stabilityRegionValues[i] = CreateSegmentStability(contourPoint, inwardNormal, deflection, closestAnchorDistance, topLayerRegion.Index, i);
        }
        Lap("  deflection");
    }

    /// <summary>
    /// For every ray of every point that does not reach probe depth itself - in the top layer or by its walk - the
    /// anchor path that completes it, from where the ray ends. A walked ray ends where its walk did - at its first
    /// bend, or where the wall ran out - at depth D below the top layer: the path starts there, in the field of the
    /// layer at that height. That field was taken when its layer was the newest, so it reaches probe depth below that
    /// layer, up to D deeper than the top layer's: its distance is scaled by the share of its depth still to go down to
    /// the top layer's probe depth - (P - D) / P, half at D = P / 2, but 1 on a part not that tall, whose fields all
    /// reach down to its first layer - but only where the walk went deeper than the ray already was: a walk that only
    /// follows the part's side down to the depth the ray had ends at the part's outline, and its path would only lead
    /// back into the part, to the support the point's other rays stand on. Any other ray ends in the top layer: at
    /// every depth maximum before its exit - where it or one of its candidate rays crosses a support, see
    /// GridRayCaster.DepthMaximaAlong - with a path from there; at its exit the material only runs out, and a ray
    /// pointing back out of the part is deepest right at its start, which it does not rise into: no maximum. A ray that
    /// reaches probe depth itself keeps that connection, however much longer it is. Which of a ray's switches, if any,
    /// the point takes is decided once their cantilevers are known - see SwitchesByDeflection. Per point, the rays with
    /// at least one switch, each with all of them and the field its path starts in.
    /// </summary>
    private static List<(Ray ray, List<(double at, double depth, double path, AnchorPathField.LayerDistances field)> options)>[] FindAnchorPathSwitches(
        List<PointRays> pointRays, GridRayCaster grid, IReadOnlyList<AnchorPathField.LayerDistances> fields, StabilityAnalysisSettings settings)
    {
        double deepest = grid.DeepestLevelDepth;
        var top = fields[^1];
        AnchorPathField.LayerDistances FieldAt(double height)
        {
            var best = top;
            foreach (var field in fields)
                if (Math.Abs(field.Height - height) < Math.Abs(best.Height - height))
                    best = field;
            return best;
        }
        var result = new List<(Ray, List<(double, double, double, AnchorPathField.LayerDistances)>)>[pointRays.Count];
        for (int k = 0; k < pointRays.Count; k++)
        {
            var switches = result[k] = new List<(Ray, List<(double, double, double, AnchorPathField.LayerDistances)>)>();
            var origin = pointRays[k].AnalysisPoint;
            float fromPoint = top.DistanceNear(origin.X * Accuracy, origin.Y * Accuracy);
            foreach (var ray in pointRays[k].Rays)
            {
                if (ray.ReachedDepth >= deepest - RayGeometry.SliceContactToleranceMm)
                    continue;
                var options = new List<(double, double, double, AnchorPathField.LayerDistances)>();
                (double x, double y) Along(double at) => ((origin.X + Math.Cos(ray.Orientation) * at / Accuracy) * Accuracy,
                    (origin.Y + Math.Sin(ray.Orientation) * at / Accuracy) * Accuracy);
                bool walked = !double.IsNaN(ray.WalkEndDepth) && ray.WalkPath is { Length: > 0 };
                double exit = ray.ExitDistance;
                // The field a path starts in from a depth D below the top layer - the top layer's own at D = 0 - and
                // the share of its distance that counts: a lower layer's field was taken when that layer was the
                // newest, so it reaches probe depth below it, D deeper; the share still to go down to the top layer's
                // probe depth is (P - D) / P, but 1 on a part not that tall, whose fields all reach its first layer.
                (AnchorPathField.LayerDistances field, double still) FieldFrom(double depth)
                {
                    if (!(depth > 0))
                        return (top, 1);
                    var field = FieldAt(top.Height - depth);
                    double span = field.Height - field.BottomHeight, toGo = field.Height - (top.Height - deepest);
                    return (field, span > 0 ? Math.Clamp(toGo / span, 0, 1) : 0);
                }
                // The path from a point of the ray at a distance along it and a depth below the top layer.
                double PathAt(double at, double depth)
                {
                    var (field, still) = FieldFrom(depth);
                    var (x, y) = Along(at);
                    return field.DistanceNear(x, y) * still;
                }

                Func<double, double>? pastExit = walked
                    ? at => { var (x, y) = Along(at); return grid.WallDepthAt(x, y, WalkDepthAt(ray.WalkPath!, at),
                        ConnectivityLayerDistanceMm + RayGeometry.SliceContactToleranceMm); }
                    : null;
                var candidates = grid.DepthMaximaAlong(origin, ray.Orientation, exit, settings.AnchorPathCellMm, out var atExit,
                    pastExit: pastExit, endMm: ray.WalkEndDistance);
                if (settings.SwitchCandidateRaysEachSide > 0)
                    AddSectorCandidates(candidates, grid.SectorSupportDistances(origin, ray.Orientation, exit,
                        settings.AnchorPathCellMm, settings.RayCount, settings.SwitchCandidateRaysEachSide),
                        at => grid.DepthAlong(origin, ray.Orientation, at), settings.AnchorPathCellMm);
                foreach (var (at, depth) in candidates)
                {
                    if (depth <= 0)
                        continue;
                    if (at <= exit || !walked)
                    {
                        var (x, y) = Along(at);
                        double path = at + top.DistanceAt(x, y);
                        if (!double.IsPositiveInfinity(path))
                            options.Add((at, depth, path, top));
                    }
                    else
                    {
                        // on the wall: the cantilever is as deep there as the walk, the support under it is its path
                        double wallDepth = WalkDepthAt(ray.WalkPath!, at);
                        double path = PathAt(at, wallDepth);
                        if (!double.IsPositiveInfinity(path))
                            options.Add((at, wallDepth, at + path, FieldFrom(wallDepth).field));
                    }
                }

                // The ray's end - where its walk ended, or its exit where it did not walk - under HeadsForAnchor: its
                // path against the one a step back the way the ray came, along the walk or the top layer.
                if (walked)
                {
                    double end = ray.WalkEndDistance, endDepth = ray.WalkEndDepth;
                    double path = PathAt(end, endDepth);
                    var walk = ray.WalkPath!;
                    var (backAt, backDepth) = walk.Length >= 2 ? walk[^2] : (Math.Max(0, end - settings.AnchorPathCellMm), 0.0);
                    if (!double.IsPositiveInfinity(path) && HeadsForAnchor(path, path, PathAt(backAt, backDepth), fromPoint))
                        options.Add((end, endDepth, end + path, FieldFrom(endDepth).field));
                }
                else if (atExit is var (exitAt, exitDepth))
                {
                    var (sx, sy) = Along(exitAt);
                    float distance = top.DistanceAt(sx, sy);
                    if (!float.IsPositiveInfinity(distance) && HeadsForAnchor(distance, PathAt(exit, 0),
                            PathAt(Math.Max(0, exit - settings.AnchorPathCellMm), 0), fromPoint))
                        options.Add((exitAt, exitDepth, exitAt + distance, top));
                }
                if (options.Count > 0)
                    switches.Add((ray, options));
            }
        }
        return result;
    }

    /// <summary>
    /// Whether a ray completed from where it ends - its exit, or where its walk ended - heads for an anchor rather than
    /// away from one: the anchor path distance does not grow over the ray's last step to its end - along the top
    /// layer to its exit, or down the walk's last step - and the path from the switch is shorter than the analysis
    /// point's own. On a wedge held by pins on the side away from its edge, every ray toward the edge leads away from
    /// the pins and is not completed there.
    /// </summary>
    /// <param name="fromSwitch">The path's length from the switch, as the completion takes it.</param>
    /// <param name="atEnd">The anchor path distance where the ray ends, and a step back the way it came.</param>
    /// <param name="fromPoint">The analysis point's anchor path distance; infinity where it floats free.</param>
    private static bool HeadsForAnchor(double fromSwitch, double atEnd, double beforeEnd, float fromPoint) =>
        fromSwitch < fromPoint && !(atEnd > beforeEnd);

    // The depth of a walked wall at a distance along the ray: where the walk's pivot passed it, between the slices the
    // walk stepped onto; where the wall drops straight down there, the top of the drop.
    private static double WalkDepthAt((double Distance, double Depth)[] walk, double at)
    {
        for (int i = 0; i < walk.Length; i++)
            if (walk[i].Distance >= at - 1e-9)
            {
                if (i == 0 || walk[i].Distance <= walk[i - 1].Distance + 1e-9)
                    return walk[i].Depth;
                var (d0, z0) = walk[i - 1];
                return z0 + (walk[i].Depth - z0) * (at - d0) / (walk[i].Distance - d0);
            }
        return walk[^1].Depth;
    }

    /// <summary>
    /// Switches for direct rays. A direct ray keeps its connection, however long - but where the depth under it falls
    /// back before its anchor, something holds it up on the way: a support, a column, a rib reaching down. Every local
    /// depth maximum of the ray - the deepest stretch of each such bump, risen into along the ray and fallen from to
    /// material still there, see GridRayCaster.FindDepthFalls - is a candidate: the ray completed by the anchor path from
    /// the bump's start, as a ray not reaching probe depth is completed - see SwitchToAnchorPath. Each is one of the
    /// ray's options, taken or not by the deflection it leaves - see SwitchesByDeflection. It keeps the mid region the direct ray had - Ray.MidRegionLimit: the top
    /// layer between the support and the far anchor is not one with the support, and a thin wall under a long skin does
    /// not turn as the skin beyond it shrinks. Given the whole top layer out to the exit instead, 97mm against 40, a point
    /// on GMPPU went from 0.006 to 0.026. Returns, for every direct ray with any, its index and its switches.
    /// </summary>
    private static List<(int index, List<Ray> options)> SwitchDirectRays(PointRays spider, GridRayCaster grid,
        AnchorPathField.LayerDistances top, StabilityAnalysisSettings settings,
        Func<double, double> contourBound)
    {
        var result = new List<(int, List<Ray>)>();
        double probe = grid.DeepestLevelDepth;
        var origin = spider.AnalysisPoint;
        for (int r = 0; r < spider.Rays.Count; r++)
        {
            var ray = spider.Rays[r];
            if (ray.DepthSteps is not { } steps || ray.ReachedDepth < probe - RayGeometry.SliceContactToleranceMm)
                continue;
            var options = new List<Ray>();
            var candidates = new List<(double at, double depth)>();
            // a local maximum: risen into along the ray, and fallen from at the next step to material still there
            for (int j = 1; j + 1 < steps.Length; j++)
                if (steps[j - 1].Level > steps[j].Level && steps[j + 1].Level > steps[j].Level && grid.LevelDepth(steps[j + 1].Level) > 0)
                    candidates.Add((steps[j].Distance, grid.LevelDepth(steps[j].Level)));
            if (settings.SwitchCandidateRaysEachSide > 0)
                AddSectorCandidates(candidates, grid.SectorSupportDistances(origin, ray.Orientation, ray.AnchorDistance,
                    settings.AnchorPathCellMm, settings.RayCount, settings.SwitchCandidateRaysEachSide),
                    at => grid.DepthAlong(origin, ray.Orientation, at), settings.AnchorPathCellMm);
            foreach (var (at, depth) in candidates)
            {
                if (at <= 0 || at >= ray.AnchorDistance || depth <= 0)
                    continue;
                double x = (origin.X + Math.Cos(ray.Orientation) * at / Accuracy) * Accuracy;
                double y = (origin.Y + Math.Sin(ray.Orientation) * at / Accuracy) * Accuracy;
                double distance = top.DistanceAt(x, y);
                if (double.IsPositiveInfinity(distance))
                    continue;
                var candidate = ray.Copy();
                candidate.MidRegionLimit = Math.Max(0, Math.Min(ray.MidRegionLimit, ray.ExitDistance - ray.CappedAnchorDistance));
                SwitchToAnchorPath(candidate, at, depth, at + distance, probe, contourBound(ray.Orientation));
                AimAtPathAnchor(candidate, origin, ray.Orientation, at, top, settings.AnchorPathCellMm);
                grid.SampleDepthProfiles(new List<PointRays> { new(new List<Ray> { candidate }, origin, spider.StableDepth) });
                options.Add(candidate);
            }
            if (options.Count > 0)
                result.Add((r, options));
        }
        return result;
    }

    /// <summary>
    /// Whether a point's own anchor path, across the top layer from the analysis point A to where it drops below it, or
    /// its path anchor E where that lies in the top layer, passes through material of another region of the top layer:
    /// a support the field joins to the point's region across powder, its cells taking in what only touches them. On the
    /// pin wedges the top of a pin 0.08mm beside the edge, which it reaches 0.2mm higher: a cantilever from A to it read
    /// the pin's whole depth from A on, and every point of the layer under a row of pins dropped, some below zero.
    /// </summary>
    private static bool OwnPathLeavesRegion(Point64 a, IReadOnlyList<AnchorPathField.LayerDistances> fields, GridRayCaster grid,
        LayerRegion region, Ray completion)
    {
        var top = fields[^1];
        double ax = a.X * Accuracy, ay = a.Y * Accuracy;
        foreach (var (x, y) in top.WayAcross(ax, ay, fields.Count > 1 ? fields[^2] : null))
            if (grid.InAnotherRegion(region, x, y))
                return true;
        return !double.IsNaN(completion.PathAnchorX) && top.HasCell(completion.PathAnchorX, completion.PathAnchorY)
               && grid.InAnotherRegion(region, completion.PathAnchorX, completion.PathAnchorY);
    }

    /// <summary>
    /// How far a cantilever connects its point, mm, as it is compared with the point's own anchor path - see
    /// StabilityAnalysisSettings.OwnPathConnectionFactor: a completion's switch distance and path on from there, a walked
    /// ray's walk, any other ray's distance to where it reaches probe depth.
    /// </summary>
    private static double ConnectionLength(Ray r) =>
        !double.IsNaN(r.SwitchAt) || (!double.IsNaN(r.WalkEndDepth) && r.WalkLength > 0) ? r.WalkLength : r.CappedAnchorDistance;

    /// <summary>
    /// A point none of whose rays reaches probe depth - or the first layer, on a part not that tall - and none of whose
    /// rays is completed, completed from where it stands: one cantilever from the analysis point A along its own anchor
    /// path to its path anchor E, on the ray of the fan nearest the direction A-E, switching at A itself. Its depth is
    /// read along the path as walked, as a completion's past its switch is - see ReadCompletionFromSwitch - and whether
    /// it is aimed at E is decided as for any option - see SwitchAiming. Before 2026-11-05 such a point kept only the
    /// rays that walked deepest, each a cantilever as long as its walk: on the DAP demo print a point beside a slot whose
    /// own path round the slot's end was 3mm took one walk 40mm long, 3.5 where the points around it read 0.007 - every
    /// completion from a walk's end was longer than the point's own path, and none is taken that does not lead closer
    /// (HeadsForAnchor). Null where the point's own field has no path, or - unless always - a ray reaches probe depth.
    /// With always, the same cantilever for any point - see OwnPathConnection.
    /// </summary>
    private static (Ray ray, Ray completed)? CompleteFromPoint(PointRays point, GridRayCaster grid, AnchorPathField.LayerDistances top,
        StabilityAnalysisSettings settings, Func<double, double> contourBound, bool always = false)
    {
        if (point.Rays.Count == 0
            || !always && point.Rays.Max(r => r.ReachedDepth) >= grid.DeepestLevelDepth - RayGeometry.SliceContactToleranceMm)
            return null;
        double ax = point.AnalysisPoint.X * Accuracy, ay = point.AnalysisPoint.Y * Accuracy;
        double path = top.DistanceNear(ax, ay);
        if (double.IsPositiveInfinity(path) || top.AnchorNear(ax, ay) is not { } anchor)
            return null;
        double toward = Math.Atan2(anchor.y - ay, anchor.x - ax);
        static double Off(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, 2 * Math.PI));
        var ray = point.Rays.MinBy(r => Off(r.Orientation, toward))!;
        var completed = ray.Copy();
        SwitchToAnchorPath(completed, 0, grid.DepthAlong(point.AnalysisPoint, ray.Orientation, 0), path, grid.DeepestLevelDepth,
            contourBound(ray.Orientation));
        AimAtPathAnchor(completed, point.AnalysisPoint, ray.Orientation, 0, top, settings.AnchorPathCellMm);
        return (ray, completed);
    }

    /// <summary>
    /// Completes a ray by its anchor path: the ray as it is out to the switch point - its own depth profile, and its
    /// walk where it walked - then a part as long as the path, along which nothing is measured. Its depth there goes
    /// on straight from the switch point at the ray's own slope up to it - the switch depth over the switch distance
    /// - but no steeper than the straight rise to probe depth at the path's end: either is a straight line from the
    /// switch point, so the weaker one is the one ending shallower, and the cantilever is never taken stiffer than
    /// that. At the path's end it steps down to probe depth: a path ends over material reaching straight down there,
    /// as a stem does. The curling part stays that of the ray's own walk - its cap node, or out to its exit where it
    /// did not walk. The ray then reaches probe depth and is in the spider, taken or not by the deflection it leaves -
    /// see SwitchesByDeflection.
    /// </summary>
    private static void SwitchToAnchorPath(Ray ray, double at, double depth, double path, double probeDepth, double contourBound)
    {
        double slope = at > 0 ? depth / at : 0;
        double end = Math.Min(probeDepth, depth + Math.Max(slope, 0) * (path - at));
        if (double.IsPositiveInfinity(ray.CapDistance))
            ray.CapDistance = Math.Max(Math.Min(path, contourBound), ray.ExitDistance);
        if (!double.IsNaN(ray.WalkEndDepth) && at >= ray.AnchorDistance)
        {
            // from its walk: the walk stays as it was out to the switch, the path follows
            var walk = ray.WalkProfile is { Length: > 0 } && ray.WalkLength > 0
                ? ray.WalkProfile.Where(p => p.Distance <= at + 1e-9).ToList() : new List<(double Distance, double Depth)>();
            if (walk.Count == 0 || walk[^1].Distance < at - 1e-9)
                walk.Add((at, depth));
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
        ray.SwitchDepth = depth;
    }

    /// <summary>
    /// A chosen completion re-read from its switch point S to its path anchor E, where the path is more than
    /// StabilityAnalysisSettings.CompletionReanalysisShare of its lever: the ramp to probe depth at E that
    /// SwitchToAnchorPath assumes then decides most of the cantilever. The depth map is read along the straight line S-E
    /// every depth grid cell, and only then is each sample mapped onto the cantilever as the ramp was: by its distance
    /// to E, scaled to the completed part - progress toward E on an aimed cantilever, evenly over the path's length on
    /// one along its own ray - stepping down to probe depth at E as before. Where S-E crosses no
    /// material of the top layer - an open slot the path goes round, or the wall outside the top layer the path goes
    /// down to E - the depth runs straight from the material before the gap to the material after it, from S's own
    /// depth before the first and to probe depth at E after the last. One not aimed at E takes its path as walked
    /// instead - see Ray.PathProfile. Only the chosen are read, after the choice, which the ramps decided - and before
    /// it those aimed beside a direct ray, to be weighed against it - see SwitchAiming.Aim; each once.
    /// </summary>
    /// <param name="hullExitFrom">The contour bound from a point in a direction, mm - see RayGeometry.HullExits.</param>
    private static void ReadCompletionFromSwitch(Ray ray, GridRayCaster grid, StabilityAnalysisSettings settings,
        Func<Point64, double, double> hullExitFrom)
    {
        if (ray.ReadFromSwitch || double.IsNaN(ray.SwitchAt) || double.IsNaN(ray.PathAnchorX) || double.IsNaN(ray.SwitchX)
            || ray.WalkProfile is not { Length: > 0 } profile)
            return;
        ray.ReadFromSwitch = true;
        double s = ray.SwitchAt, end = profile[^1].Distance;
        if (!(end > 0) || (end - s) / end <= settings.CompletionReanalysisShare)
            return;
        double probe = grid.DeepestLevelDepth;
        double dx = ray.PathAnchorX - ray.SwitchX, dy = ray.PathAnchorY - ray.SwitchY, length = Math.Sqrt(dx * dx + dy * dy);
        var read = new List<(double Distance, double Depth)>();
        foreach (var p in profile)
            if (p.Distance <= s + 1e-9)
                read.Add(p);
        // one not aimed at E is read along its path as walked - see Ray.PathProfile: S-E may cross only powder where the
        // path runs back through the part
        if (ray.PathProfile is { } walked)
            read.AddRange(walked);
        else
        {
            int n = Math.Max(1, (int)Math.Ceiling(length / settings.DepthGridCellMm));
            var depth = new double[n + 1];
            depth[0] = ray.SwitchDepth;
            for (int i = 1; i < n; i++)
                depth[i] = Math.Min(probe, grid.DepthAt(ray.SwitchX + dx * i / n, ray.SwitchY + dy * i / n));
            depth[n] = probe; // the path reaches probe depth at E, often down a wall outside the top layer
            // gaps: straight across from the material before to the material after
            for (int i = 1; i <= n; i++)
            {
                if (depth[i] > 0)
                    continue;
                int j = i;
                while (j <= n && depth[j] <= 0)
                    j++;
                for (int m = i; m < j; m++)
                    depth[m] = depth[i - 1] + (depth[j] - depth[i - 1]) * (m - i + 1) / (j - i + 1);
                i = j - 1;
            }
            // each sample placed as the completion maps its path: by its distance to E, scaled to what is left of the
            // lever at S - on an aimed cantilever |A-E| - |P-E|, behind A where S is further from E than A is
            for (int i = 0; i <= n; i++)
                if (i == n || depth[i] != depth[i + 1] || (i > 0 && depth[i] != depth[i - 1]))
                    read.Add((end - length * (n - i) / n * (end - s) / length, depth[i]));
        }
        ray.WalkProfile = read.ToArray();

        // It curls as a ray along S-E would: out to where S-E leaves the convex hull of the point's contour - the
        // contour bound from S - mapped as the samples are, but not short of its own exit. Its own direction may run
        // out over the edge at once while its lever runs on along it: on the cut end of a half dome, a completion
        // 9 degrees off the cut face curled 1.4mm where its lever ran 25mm along the face.
        // where its path passes under the top layer with a gap, it curls out to there - see Ray.CapAlongPath
        double hull = hullExitFrom(new Point64(ray.SwitchX / Accuracy, ray.SwitchY / Accuracy), Math.Atan2(dy, dx));
        if (hull > 0 && !ray.CapAlongPath)
            ray.CapDistance = Math.Max(end - (length - Math.Min(hull, length)) * (end - s) / length, ray.ExitDistance);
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
            Accuracy, settings.ProbeWindowMm, bottomStep, touchedCells: settings.AnchorPathTouchedCells);
    }




    private static string FormatDuration(double seconds)
    {
        var t = TimeSpan.FromSeconds(seconds);
        return t.TotalHours >= 1 ? $"{(int)t.TotalHours}h{t.Minutes:00}m" : $"{t.Minutes:00}:{t.Seconds:00}";
    }



    // How far before its anchor a ray may enter a level and still count as entering it at the anchor, the cliff into a
    // deeper body - see GridRayCaster.HeldLevelBeforeCliff: one melt track's width. A real cliff is that blurred in the
    // part, and a cell or three on the depth grid.
    internal const double CliffWindowMm = 0.15;


    /// <summary>
    /// The points inside the layer's regions where its area is new since the analysed layer before, by region index -
    /// see InteriorPointsOf. Taken once from the whole slice, each point given to the innermost region whose contour
    /// holds it - as LayerRegion gives a hole to the smallest contour holding it - and kept clear of the contour points
    /// of every region.
    /// </summary>
    private static Dictionary<int, List<(Point64 point, Point64 inwardNormal)>> InteriorPointsByRegion(Paths64 layer,
        List<LayerRegion> regions, Paths64 analysedBefore)
    {
        var byRegion = new Dictionary<int, List<(Point64, Point64)>>();
        var contour = new List<(Point64 contourPoint, Point64 inwardNormal)>();
        foreach (var region in regions)
            foreach (var path in region.ContourAndHoles)
            {
                SampleContour(path, out var samples, AnalysisPointSpacingMm, CornerPointThresholdDeg, DirectionChangeThresholdDeg);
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
                if (p.point.X >= o.bounds.left && p.point.X <= o.bounds.right && p.point.Y >= o.bounds.top && p.point.Y <= o.bounds.bottom
                    && Clipper.PointInPolygon(p.point, o.contour) == PointInPolygonResult.IsInside)
                {
                    (byRegion.TryGetValue(o.Index, out var list) ? list : byRegion[o.Index] = new List<(Point64, Point64)>()).Add(p);
                    break;
                }
        return byRegion;
    }

    /// <summary>
    /// The points inside the new area of a layer since the analysed layer before - see
    /// StabilityAnalysisSettings.InteriorPoints: on a world grid at the contour's point spacing, so the points of layers
    /// above one another line up, each at least InteriorPointClearance of the spacing from every point of the contour,
    /// which stands for the area along it. Found row by row on the grid, the new area's edges crossing each row once. With
    /// no inward normal: the grid point is where it is analysed from.
    /// </summary>
    private static List<(Point64 point, Point64 inwardNormal)> InteriorPointsOf(Paths64 fresh,
        IReadOnlyList<(Point64 contourPoint, Point64 inwardNormal)> contour)
    {
        var found = new List<(Point64, Point64)>();
        if (fresh.Count == 0)
            return found;
        long step = (long)Math.Round(AnalysisPointSpacingMm / Accuracy);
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
                        found.Add((new Point64(x, y), default));
        }
        return found;
    }

    // How far from every point of the contour a point inside it lies at least, as a share of the point spacing.
    private const double InteriorPointClearance = 0.75;

    /// <summary>
    /// Where a contour point is analysed from - a little inside the contour, along its inward normal - or, where the
    /// wall under it is at least stableAngleDeg steep, the point itself, flagged fully stable.
    /// </summary>
    /// <param name="stableProbeDepth">
    /// Depth in mm the fully-stable test aims for. The tracked depth closest to it is used; nothing depends
    /// on hitting it exactly, since the offset below is derived from the depth actually probed.
    /// </param>
    /// <param name="stableAngleDeg">
    /// Wall angle in degrees from horizontal at or above which a point counts as fully stable. 90 accepts
    /// only a vertical or inward-leaning wall, 45 the classic self-supporting limit.
    /// </param>
    private static Point64 PlaceAnalysisPoint(Point64 contourPoint, Point64 inwardNormal,
        List<(double, Paths64)> depthLadder, LayerRegion layerRegion, double contourOffset, double stableProbeDepth,
        double stableAngleDeg, out bool fullyStablePoint,out bool structureTooThin, bool thinWallStableProbe = false)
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
            // A wall thinner than stableOffset ends before testPoint however steep it is - see
            // StabilityAnalysisSettings.ThinWallStableProbe.
            if (!IsPointOutsideContour(testPoint, probeLayer)
                || thinWallStableProbe && !IsPointOutsideContour(contourPoint + new Point64(inwardNormal, stableOffset / 2), probeLayer))
            {
                fullyStablePoint = true;
                structureTooThin = false;
                return contourPoint;
            }
        }

        //find a point with a small offset which is inside the contour
        bool pointOutside;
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

    /// <summary>A point of a region not joined to the build plate: flagged unsupported, -1 in place of a deflection.</summary>
    private SegmentStability CreateUnsupported(Point64 contourPoint, Point64 inwardNormal, int regionIndex, int pointIndex)
    {
        Point2D center = new Point2D() { X = contourPoint.X * Accuracy, Y = contourPoint.Y * Accuracy };
        return new SegmentStability(center, new StabilityValues(0, 0, 0, -1, 0, false, false, true), regionIndex, pointIndex)
            { InwardNormal = UnitNormal(inwardNormal) };
    }

    private SegmentStability CreateSegmentStability(Point64 contourPoint, Point64 inwardNormal, double deformation, double shortestDistanceToMid, int regionIndex, int pointIndex,
        bool fullyStable = false)
    {

        Point2D center = new Point2D() { X = contourPoint.X * Accuracy, Y = contourPoint.Y * Accuracy };

        StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, 0, 0, deformation, 0, fullyStable, false, false);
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
    /// <param name="spacing">Target distance in mm between successive samples.</param>
    /// <param name="cornerPointThresholdDeg">Interior angle in degrees below which a vertex is always sampled.</param>
    /// <param name="directionChangeThresholdDeg">
    /// Heading change in degrees, accumulated since the previous forced sample, that forces a new one.
    /// This is scale free: it bounds how far the contour can turn between samples regardless of how finely
    /// the turn is subdivided, so a small rounded feature gets roughly 360/threshold points around it.
    /// </param>
    private static void SampleContour(Path64 path, out List<(Point64, Point64)> contourPointsAndNormals,
        double spacing, double cornerPointThresholdDeg, double directionChangeThresholdDeg)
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

            contourPointsAndNormals.Add((contourPoint, inwardNormal));
        }
    }


    private static Point64 Normalize(Point64 vector)
    {
        var dx = vector.X;
        var dy = vector.Y;
        var length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
        return new Point64(vector, 1.0 / length);
    }

    private Paths64 CreateClipperPaths(PolylineLayer layer)
    {
        List<Path64> paths = new List<Path64>();
        foreach (var layerPolyline in layer.Polylines)
        {
            List<Point64> points = new List<Point64>();
            foreach (var point in layerPolyline.Points)
            {
                points.Add(new Point64(point.X / Accuracy, point.Y / Accuracy));
            }

            paths.Add(new Path64(points));
        }

        return new Paths64(paths);
    }

}





