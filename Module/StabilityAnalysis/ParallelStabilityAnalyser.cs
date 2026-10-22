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
    internal static readonly (double depth, double step)[] LadderResolution = { (1.0, 0.1), (2.0, 0.2), (6.0, 0.3), (100.0, 0.5) };
    private const double CornerPointThresholdDeg = 135;
    private const double DirectionChangeThresholdDeg = 45;
    // Depth spacing of the slices probed when checking whether a ray connects downwards to its anchor.
    // Finer costs more Clipper passes; coarser risks breaking the contact chain on a steeply tilted thin
    // wall, where the wall shifts sideways by more than its own thickness between probed slices.
    private const double ConnectivityLayerDistanceMm = 0.1;
    // Where between tip and anchor each cantilever's depth profile is sampled with DepthProfileResolution.TwoSamples,
    // as fractions of its ramp depth; see GridRayCaster.SampleDepthProfiles.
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

        AnalyseOnDepthGrid(layers, ClipperLayers, ladderBuilder, analysedLayers, settings, stabilityResults);
        Console.WriteLine($"writing {allLayersFile} ...");
        using (Profile.Measure("point cloud export"))
        {
            ParaViewExporter exporter = new ParaViewExporter();
            foreach (int i in analysedLayers)
                exporter.ExportToCSV(stabilityResults[i], allLayersFile, layers[i].Height, i, true);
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
    /// which of them are fully stable, and the analysis points of the rest; with buildRegionGrids also the edge grid
    /// of every region with points to analyse, for the grid caster.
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

    // Phase 1 of a layer's analysis: everything that reads only the layer's own depth ladder.
    private PreparedLayer PrepareLayer(List<(double, Paths64)> depthLadder, bool buildRegionGrids)
    {
        var topLayerRegions = LayerRegion.CreateConnectionRegions(depthLadder.Last().Item2);

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var prepared = new PreparedLayer();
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
            var tooThin = new bool[contourPoints.Count];
            for (int i = 0; i < contourPoints.Count; i++)
            {
                var (contourPoint, inwardNormal) = contourPoints[i];
                var analysisPoint = PlaceAnalysisPoint(contourPoint, inwardNormal, depthLadder, topLayerRegion, 0.3, FullyStableProbeDepthMm, FullyStableWallAngleDeg, out bool fullyStablePoint, out bool structureTooThin);
                tooThin[i] = structureTooThin;
                if (fullyStablePoint)
                {
                    // at its contour point, as every analysed point is, and marked: a wall steep enough to hold itself
                    stabilityRegionValues[i] = CreateSegmentStability(contourPoint, inwardNormal, 0, 0, 0, 0, topLayerRegion.Index, i, fullyStable: true);
                }
                else
                {
                    analysisPoints.Add((analysisPoint, i));
                }
            }

            if (buildRegionGrids && analysisPoints.Count > 0)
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
    /// The switches a point takes, chosen by the deflection they leave - see StabilityAnalysisSettings.SwitchesByDeflection.
    /// Which of all the point's rays to keep: they are its own spider - completed rays, which switched, among them -
    /// followed by one switch for each of the direct rays alternatives names, all unfactorized. The factors scale a
    /// cantilever's curl and anchor rotation, not its stiffness; on a straight edge they are about 1, and only the
    /// chosen rays are factorized after. Each choice - a completed ray in or out, a direct ray on
    /// its connection or its switch - only adds or takes away its cantilever's share of the point's system, so a set
    /// of choices costs a sum and one solve. From all switches taken, and from none, each step makes the one change that
    /// lowers the deflection most, until none does; the lower of the two ends wins. Starting from all, two switches
    /// that only hold the point together - to supports on either side - stay together.
    /// </summary>
    private static bool[] SwitchesByDeflection(List<FactorizedRay> all, int own, bool[] completed,
        List<(int index, Ray candidate)> alternatives, Func<FactorizedRay, (double[] stiffness, double[] load)> contribution)
    {
        var shares = all.Select(contribution).ToArray();
        var choices = new List<int>();          // the completed rays, then the alternatives: own + j
        for (int i = 0; i < own; i++)
            if (completed[i])
                choices.Add(i);
        for (int j = 0; j < alternatives.Count; j++)
            choices.Add(own + j);
        if (choices.Count == 0)
            return Enumerable.Range(0, all.Count).Select(i => i < own).ToArray();

        bool[] Included(bool[] taken)
        {
            var included = new bool[all.Count];
            for (int i = 0; i < own; i++)
                included[i] = !completed[i];
            for (int c = 0; c < choices.Count; c++)
            {
                int i = choices[c];
                if (i < own)
                    included[i] = taken[c];
                else if (taken[c])
                {
                    included[i] = true;
                    included[alternatives[i - own].index] = false;
                }
            }
            return included;
        }
        double Deflection(bool[] taken)
        {
            var included = Included(taken);
            var k = new double[6];
            var f = new double[3];
            bool any = false;
            for (int i = 0; i < included.Length; i++)
                if (included[i])
                {
                    any = true;
                    for (int m = 0; m < 6; m++) k[m] += shares[i].stiffness[m];
                    for (int m = 0; m < 3; m++) f[m] += shares[i].load[m];
                }
            double w = any ? RayCantileverAnalyser.Solve3x3Symmetric(k, f) : double.NaN;
            return double.IsFinite(w) ? w : double.PositiveInfinity;
        }
        (bool[] taken, double deflection) Descend(bool start)
        {
            var taken = Enumerable.Repeat(start, choices.Count).ToArray();
            double current = Deflection(taken);
            while (true)
            {
                int bestFlip = -1;
                double best = current;
                for (int c = 0; c < choices.Count; c++)
                {
                    taken[c] = !taken[c];
                    double w = Deflection(taken);
                    taken[c] = !taken[c];
                    if (w < best - 1e-12)
                        (bestFlip, best) = (c, w);
                }
                if (bestFlip < 0)
                    return (taken, current);
                taken[bestFlip] = !taken[bestFlip];
                current = best;
            }
        }
        var fromAll = Descend(true);
        var fromNone = Descend(false);
        return Included(fromAll.deflection <= fromNone.deflection ? fromAll.taken : fromNone.taken);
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

    /// <summary>
    /// The factorization of the fine fan, shared per sector: the rays of each sector of the RayCount fan take the
    /// factors of the one nearest the sector's centre, factorized as a RayCount fan. Each ray adds its stiffness and
    /// load to the point's system, so the fine fan's deflection is that of RayCount rays each averaged over its
    /// sector; only the factorization, whose cost grows with the square of the ray count, is not done per ray. Against
    /// factorizing all 160 rays: median change 0.00%, at most 9% at a point, factorization 8.4 -> 0.9 s.
    /// </summary>
    private static List<FactorizedPointRays> FactorizeSharedPerSector(GridRayCaster grid, List<PointRays> spider, LayerRegion region,
        int rayCount, IReadOnlyList<Point64> edgePoints)
    {
        double step = 2 * Math.PI / rayCount;
        int SectorOf(Ray r) => ((int)Math.Round(r.Orientation / step) % rayCount + rayCount) % rayCount;
        double OffCentre(Ray r) => Math.Abs(Math.IEEERemainder(r.Orientation, step));
        var central = spider.Select(p => new PointRays(
            p.Rays.GroupBy(SectorOf).Select(g => g.MinBy(OffCentre)!).ToList(), p.AnalysisPoint, p.StableDepth)).ToList();
        var factorized = grid.Factorize(central, region, rayCount, 0, edgePoints);
        var result = new List<FactorizedPointRays>(spider.Count);
        for (int k = 0; k < spider.Count; k++)
        {
            var bySector = new Dictionary<int, FactorizedRay>();
            for (int i = 0; i < central[k].Rays.Count; i++)
                bySector[SectorOf(central[k].Rays[i])] = factorized[k].Rays[i];
            var rays = spider[k].Rays.Select(r =>
            {
                var f = bySector[SectorOf(r)];
                return new FactorizedRay(r, f.MidFactor, f.OverhangFactor);
            }).ToList();
            result.Add(new FactorizedPointRays(rays, spider[k].AnalysisPoint, spider[k].StableDepth));
        }
        return result;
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
        var pointRays = grid.CastRays(analysisPointList, topLayerRegion, settings.RayCount * settings.FineFanRaysPerSector);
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
            contourPaths.Add(RayGeometry.PathContaining(contourPoints[points[k].contourPointIndex].contourPoint,
                topLayerRegion.ContourAndHoles));
        grid.WalkDownTiltedWalls(pointRays, contourPaths, ConnectivityLayerDistanceMm);

        // Which rays switch to an anchor path, with the walks done: only recorded in a dry run; otherwise each such
        // ray becomes a cantilever out to where it switches and on along its path. It curls as far as its own
        // unidirectional walk would have let it - see WalkTrace.Finish - or out to its exit where it did not walk.
        Lap("  walk");
        var switches = anchorPaths != null ? FindAnchorPathSwitches(pointRays, grid, anchorPaths, settings) : null;
        var dryRun = switches?.Select(list => list.Select(w => (w.ray.Orientation * 180 / Math.PI, w.at, w.depth, w.path)).ToList()).ToArray();
        var switched = new HashSet<Ray>();
        if (switches != null && settings.AnchorPath == AnchorPathMode.SwitchRays)
            for (int k = 0; k < switches.Length; k++)
                foreach (var w in switches[k])
                {
                    switched.Add(w.ray);
                    SwitchToAnchorPath(w.ray, w.at, w.depth, w.path, grid.DeepestLevelDepth);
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

        // Where the depth under a cantilever falls back before its anchor - over a support or a rib under it - and
        // then its depth profile between tip and anchor, where the underside is curved rather than flat.
        grid.FindDepthFalls(spider, switched);
        var profileFractions = settings.DepthProfile == DepthProfileResolution.TwoSamples ? ProfileSampleFractions : null;
        grid.SampleDepthProfiles(spider, profileFractions);

        // The stiffness rule's yardstick, the stiffest direct ray of each point, taken before any direct ray switches
        // to a support under it: a direct ray that does so is only measured against itself.
        var stiffness = new Func<Ray, double>[spider.Count];
        var stiffestDirect = new double[spider.Count];
        for (int k = 0; k < spider.Count; k++)
        {
            stiffness[k] = TipStiffnessOf(spider[k], contourPoints[points[k].contourPointIndex].contourPoint, settings);
            var direct = spider[k].Rays.Where(r => !switched.Contains(r)).ToList();
            stiffestDirect[k] = direct.Count > 0 ? direct.Max(stiffness[k]) : double.NaN;
        }
        var alternatives = settings.SwitchesByDeflection ? new List<(int index, Ray candidate)>[spider.Count] : null;
        if (anchorPaths != null)
            for (int k = 0; k < spider.Count; k++)
            {
                if (alternatives != null)
                    alternatives[k] = new List<(int, Ray)>();
                foreach (var w in SwitchDirectRays(spider[k], switched, grid, anchorPaths[^1], stiffness[k], profileFractions, settings, alternatives?[k]))
                    dryRun?[k].Add((w.ray.Orientation * 180 / Math.PI, w.at, w.depth, w.path));
            }

        if (switched.Count > 0 && alternatives == null)
            for (int k = 0; k < spider.Count; k++)
                KeepSwitchedStifferThanDirect(spider[k], switched, stiffestDirect[k], stiffness[k], settings);

        // The switches chosen by the deflection they leave, on the cantilevers unfactorized: only the chosen are
        // factorized after.
        if (alternatives != null)
            for (int k = 0; k < spider.Count; k++)
            {
                var (contourPoint, _) = contourPoints[points[k].contourPointIndex];
                double offset = Math.Sqrt(Clipper.DistanceSqr(points[k].analysisPoint, contourPoint)) * Accuracy;
                var point = spider[k];
                var all = point.Rays.Concat(alternatives[k]?.Select(a => a.candidate) ?? Enumerable.Empty<Ray>())
                    .Select(r => new FactorizedRay(r, 1)).ToList();
                var chosen = SwitchesByDeflection(all, point.Rays.Count, point.Rays.Select(switched.Contains).ToArray(),
                    alternatives[k] ?? new List<(int, Ray)>(),
                    r => analyser.Contribution(r, settings, point.StableDepth, offset, points[k].analysisPoint, contourPoint));
                var rays = point.Rays.Concat(alternatives[k]?.Select(a => a.candidate) ?? Enumerable.Empty<Ray>())
                    .Where((_, i) => chosen[i]).ToList();
                spider[k] = new PointRays(rays, point.AnalysisPoint, point.StableDepth);
            }

        Lap("  spider + depth profiles");
        var edgePoints = points.Select(p => contourPoints[p.contourPointIndex].contourPoint).ToList();
        var factorizedPointRays = settings.FineFanRaysPerSector == 1
            ? grid.Factorize(spider, topLayerRegion, settings.RayCount, 0, edgePoints)
            : FactorizeSharedPerSector(grid, spider, topLayerRegion, settings.RayCount, edgePoints);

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
    /// 1 on a part not that tall, whose fields all reach down to its first layer - but only where the walk went deeper
    /// than the ray already was: a walk that only follows the part's side down to the depth the ray had ends at the
    /// part's outline, and its path would only lead back into the part, to the support the point's other rays
    /// stand on. Any other ray ends in the top layer: at the depth maximum before its exit - where it crosses a
    /// support - where the length out to there plus the anchor path distance from there is shortest; at its exit
    /// the material only runs out. A ray that reaches probe depth itself keeps that connection, however much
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
                if (ray.ReachedDepth >= deepest - RayGeometry.SliceContactToleranceMm)
                    continue;
                // completed from its walk's end only where the walk went on down past the ray's own depth: one that
                // only followed the part's side to the depth it already had ends at the part's outline
                if (!double.IsNaN(ray.WalkEndDepth) && ray.ReachedDepth > ray.MaxDepth + 1e-9)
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
                var candidates = grid.DepthMaximaAlong(origin, ray.Orientation, ray.ExitDistance, settings.AnchorPathCellMm);
                if (settings.SwitchCandidateRaysEachSide > 0)
                    AddSectorCandidates(candidates, grid.SectorSupportDistances(origin, ray.Orientation, ray.ExitDistance,
                        settings.AnchorPathCellMm, settings.RayCount * settings.FineFanRaysPerSector, settings.SwitchCandidateRaysEachSide),
                        at => grid.DepthAlong(origin, ray.Orientation, at), settings.AnchorPathCellMm);
                foreach (var (at, depth) in candidates)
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
    /// <param name="stiffestDirect">The stiffest direct ray's stiffness, before any direct ray switched; NaN for none.</param>
    private static void KeepSwitchedStifferThanDirect(PointRays spider, HashSet<Ray> switched, double stiffestDirect,
        Func<Ray, double> stiffness, StabilityAnalysisSettings settings)
    {
        if (double.IsNaN(stiffestDirect))
            return;
        spider.Rays.RemoveAll(r => switched.Contains(r) && stiffness(r) < settings.AnchorPathStiffnessMargin * stiffestDirect);
    }

    // A ray's stiffness against a force at its tip, as a cantilever of this point - see RayCantileverAnalyser.TipStiffness.
    private static Func<Ray, double> TipStiffnessOf(PointRays spider, Point64 contourPoint, StabilityAnalysisSettings settings)
    {
        double nx = spider.AnalysisPoint.X - contourPoint.X, ny = spider.AnalysisPoint.Y - contourPoint.Y;
        double norm = Math.Sqrt(nx * nx + ny * ny);
        double contourOffset = norm * Accuracy;
        return ray =>
        {
            double edgeBehind = norm > 0 ? RayCantileverAnalyser.EdgeBehind(ray.Orientation, nx / norm, ny / norm, contourOffset) : 0;
            return RayCantileverAnalyser.TipStiffness(ray, settings, spider.StableDepth, contourOffset, edgeBehind);
        };
    }

    /// <summary>
    /// Switches for direct rays. A direct ray keeps its connection, however long - but where the depth under it falls
    /// back before its anchor, something holds it up on the way: a support, a column, a rib reaching down. Every local
    /// depth maximum of the ray - the deepest stretch of each such bump, see GridRayCaster.FindDepthFalls - with at
    /// least AnchorPathMinDepthLips melt-pool lips under it is a candidate: the ray completed by the anchor path from
    /// the bump's start, as a ray not reaching probe depth is completed - see SwitchToAnchorPath. Of a ray's
    /// candidates the stiffest against a force at its tip wins, and it replaces the ray where it is
    /// AnchorPathStiffnessMargin times as stiff as the ray itself; only recorded in a dry run. The candidate is
    /// measured against its own direct ray, not the point's stiffest: the question is only whether this ray found a
    /// nearer support. It keeps the mid region the direct ray had - Ray.MidRegionLimit: the top layer between the
    /// support and the far anchor is not one with the support, and a thin wall under a long skin does not turn as the
    /// skin beyond it shrinks. Given the whole top layer out to the exit instead, 97mm against 40, a point on GMPPU went
    /// from 0.006 to 0.026. Returns the switches made, or that a dry run would make.
    /// </summary>
    private static List<(Ray ray, double at, double depth, double path)> SwitchDirectRays(PointRays spider, ISet<Ray> switched,
        GridRayCaster grid, AnchorPathField.LayerDistances top, Func<Ray, double> stiffness, IReadOnlyList<double>? profileFractions,
        StabilityAnalysisSettings settings, List<(int index, Ray candidate)>? alternatives = null)
    {
        var made = new List<(Ray, double, double, double)>();
        double probe = grid.DeepestLevelDepth;
        double minDepth = settings.AnchorPathMinDepthLips * settings.ProcessParameters.PowderMeltPoolDepth;
        var origin = spider.AnalysisPoint;
        for (int r = 0; r < spider.Rays.Count; r++)
        {
            var ray = spider.Rays[r];
            if (ray.DepthSteps is not { } steps || switched.Contains(ray) || ray.ReachedDepth < probe - RayGeometry.SliceContactToleranceMm)
                continue;
            Ray? best = null;
            double bestStiffness = 0, bestAt = 0, bestDepth = 0, bestPath = 0;
            var candidates = new List<(double at, double depth)>();
            for (int j = 0; j + 1 < steps.Length; j++)
            {
                // a local maximum: risen into, and fallen from at the next step
                bool risen = j == 0 || steps[j - 1].Level > steps[j].Level;
                if (risen && steps[j + 1].Level > steps[j].Level)
                    candidates.Add((steps[j].Distance, grid.LevelDepth(steps[j].Level)));
            }
            if (settings.SwitchCandidateRaysEachSide > 0)
                AddSectorCandidates(candidates, grid.SectorSupportDistances(origin, ray.Orientation, ray.AnchorDistance,
                    settings.AnchorPathCellMm, settings.RayCount * settings.FineFanRaysPerSector, settings.SwitchCandidateRaysEachSide),
                    at => grid.DepthAlong(origin, ray.Orientation, at), settings.AnchorPathCellMm);
            foreach (var (at, depth) in candidates)
            {
                if (at <= 0 || at >= ray.AnchorDistance || depth < minDepth)
                    continue;
                double x = (origin.X + Math.Cos(ray.Orientation) * at / Accuracy) * Accuracy;
                double y = (origin.Y + Math.Sin(ray.Orientation) * at / Accuracy) * Accuracy;
                double distance = top.DistanceAt(x, y);
                if (double.IsPositiveInfinity(distance))
                    continue;
                var candidate = ray.Copy();
                candidate.MidRegionLimit = Math.Max(0, Math.Min(ray.MidRegionLimit, ray.ExitDistance - ray.CappedAnchorDistance));
                SwitchToAnchorPath(candidate, at, depth, at + distance, probe);
                grid.SampleDepthProfiles(new List<PointRays> { new(new List<Ray> { candidate }, origin, spider.StableDepth) }, profileFractions);
                double candidateStiffness = stiffness(candidate);
                if (candidateStiffness > bestStiffness)
                    (best, bestStiffness, bestAt, bestDepth, bestPath) = (candidate, candidateStiffness, at, depth, at + distance);
            }
            if (best != null && alternatives != null)
            {
                // the switch is one of the point's alternatives, taken or not by the deflection it leaves
                alternatives.Add((r, best));
                continue;
            }
            if (best == null || bestStiffness < settings.AnchorPathStiffnessMargin * stiffness(ray))
                continue;
            made.Add((ray, bestAt, bestDepth, bestPath));
            if (settings.AnchorPath == AnchorPathMode.SwitchRays)
                spider.Rays[r] = best;
        }
        return made;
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



    // How far before its anchor a ray may enter a level and still count as entering it at the anchor, the cliff into a
    // deeper body - see GridRayCaster.HeldLevelBeforeCliff: one melt track's width. A real cliff is that blurred in the
    // part, and a cell or three on the depth grid.
    internal const double CliffWindowMm = 0.15;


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

    private SegmentStability CreateSegmentStability(Point64 contourPoint, Point64 inwardNormal, double deformation, double shortestDistanceToMid, double distanceToContour, double inwardDistanceToMid, int regionIndex,int pointIndex,
        bool fullyStable = false)
    {

        Point2D center = new Point2D() { X = contourPoint.X * Accuracy, Y = contourPoint.Y * Accuracy };

        StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0, deformation, inwardDistanceToMid, fullyStable, false, false);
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





