using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// Builds the depth bucket for one top layer at a time, without carrying any state between layers.
///
/// The bucket entry at depth d is the intersection of every layer from d below up to and including the top
/// layer - a sliding window of slices that all end at the same place. Tracking it incrementally, as a running
/// state advanced layer by layer, forces the whole analysis through one sequential scan and pays for every
/// layer even when only every nth is analysed. Since all the entries are nested windows sharing the same end,
/// a single downward sweep from the top layer reproduces the entire ladder instead: intersect one layer at a
/// time and snapshot wherever the ladder has an entry. Each layer is then independent and they can be
/// analysed in parallel.
///
/// Note the sweep intersects EVERY layer on the way down and only the snapshots are sparse - the depth
/// resolution decides which depths are reported, never which layers are multiplied in, so a single thin layer
/// still constrains every window that spans it.
/// </summary>
public sealed class LayerBucketBuilder
{
    private readonly IReadOnlyList<Paths64> _layers;

    // Per layer index, the ladder as (depth, the layer the entry's window starts at), deepest first. Holding
    // the window start rather than depth/thickness matters for the first layers of a build: the tracker this
    // replaces seeded every entry with layer 0, so until the build is deeper than MaxDepth an entry's content
    // is the window [0, L] whatever depth it claims.
    private readonly (double depth, int birthLayer)[][] _bucketPlan;
    private readonly (double depth, int birthLayer)[][] _slicePlan;

    // Top of each layer above the plate. An entry born at layer b and read at layer L spans exactly
    // _height[L] - _height[b] of real material, whatever depth the ladder has accumulated for it.
    private readonly double[] _height;

    /// <param name="layers">All layers of the job, bottom first.</param>
    /// <param name="layerThicknesses">Thickness of each layer, same indexing as <paramref name="layers"/>.</param>
    public LayerBucketBuilder(IReadOnlyList<Paths64> layers, IReadOnlyList<double> layerThicknesses,
        double maxDepth, List<(double, double)> depth2Resolution)
    {
        _layers = layers;
        _bucketPlan = new (double, int)[layers.Count][];
        _slicePlan = new (double, int)[layers.Count][];

        _height = new double[layers.Count];
        double accumulated = 0;
        for (int i = 0; i < layers.Count; i++)
        {
            accumulated += layerThicknesses[i];
            _height[i] = accumulated;
        }

        // The ladder is pure arithmetic - no geometry - so the whole history can be replayed for a few
        // microseconds. It has to be replayed rather than derived, because coarsening only ever deletes
        // entries and which ones survive depends on the sequence of depths seen so far.
        var bucket = new List<(double depth, int birthLayer)>();
        var slices = new List<(double depth, int birthLayer)>();

        double initialThickness = layerThicknesses[0];
        int seeded = (int)Math.Ceiling(maxDepth / initialThickness) + 1;
        for (int i = 0; i < seeded; i++)
        {
            bucket.Insert(0, (i * initialThickness, 0));
            slices.Insert(0, (i * initialThickness, 0));
        }
        Coarsen(bucket, depth2Resolution);
        _bucketPlan[0] = bucket.ToArray();
        _slicePlan[0] = slices.ToArray();

        for (int layerIndex = 1; layerIndex < layers.Count; layerIndex++)
        {
            double thickness = layerThicknesses[layerIndex];

            if (bucket[0].depth + thickness > maxDepth)
                bucket.RemoveAt(0);
            for (int i = 0; i < bucket.Count; i++)
                bucket[i] = (bucket[i].depth + thickness, bucket[i].birthLayer);
            bucket.Add((0.0, layerIndex));

            // The slices are never coarsened: the connectivity walk steps down one layer at a time.
            if (slices.Count > 0 && slices[0].depth + thickness > maxDepth)
                slices.RemoveAt(0);
            for (int i = 0; i < slices.Count; i++)
                slices[i] = (slices[i].depth + thickness, slices[i].birthLayer);
            slices.Add((0.0, layerIndex));

            Coarsen(bucket, depth2Resolution);

            _bucketPlan[layerIndex] = bucket.ToArray();
            _slicePlan[layerIndex] = slices.ToArray();
        }
    }

    /// <summary>
    /// The depth bucket for this top layer, deepest first, the last entry being the layer itself at depth 0.
    /// Pure: safe to call for different layers concurrently.
    /// </summary>
    public List<(double, Paths64)> BuildDepthLayerBucket(int layerIndex)
    {
        var plan = _bucketPlan[layerIndex];
        var result = new (double, Paths64)[plan.Length];

        // Walk the ladder from the shallowest entry down, so the running intersection only ever has to be
        // extended - the entries are nested, so nothing has to be recomputed from the top.
        Paths64 running = _layers[layerIndex];
        int coveredDownTo = layerIndex;
        for (int i = plan.Length - 1; i >= 0; i--)
        {
            while (coveredDownTo > plan[i].birthLayer && running.Count > 0)
            {
                coveredDownTo--;
                running = Intersect(running, _layers[coveredDownTo]);
            }

            // Once the window is empty every deeper one is too, so stop clipping and hand out the same
            // empty result. Callers only read it.
            // The ladder is seeded at construction with entries reaching maxDepth, so until the build is that
            // tall an entry claims more depth than lies beneath it - and all of those hold the same window,
            // the whole part so far. Reporting the claimed depth invents material: a point 2.64mm above the
            // plate came back anchored at 5.91mm. Worse, identical geometry across those entries means a ray
            // reaches them all at one distance, which is indistinguishable from a vertical wall and
            // fabricates a knee. Report what the window actually spans.
            double spanned = _height[layerIndex] - _height[plan[i].birthLayer];
            result[i] = (Math.Min(plan[i].depth, spanned), running);
        }

        // Clamping collapses the invented entries onto a single depth; keep the deepest of the run so the
        // ladder stays strictly decreasing. The duplicates carry identical geometry and contribute nothing
        // but the false plateau.
        var trimmed = new List<(double, Paths64)>(result.Length);
        foreach (var entry in result)
            if (trimmed.Count == 0 || entry.Item1 < trimmed[^1].Item1 - 1e-9)
                trimmed.Add(entry);

        return trimmed;
    }

    /// <summary>
    /// The layers as they were sliced, un-intersected, deepest first - what the connectivity walk needs.
    /// No clipping involved, this is a window of the input.
    /// </summary>
    public List<(double depth, Paths64 slice)> BuildRawSlices(int layerIndex)
    {
        var plan = _slicePlan[layerIndex];
        var result = new List<(double, Paths64)>(plan.Length);
        foreach (var (depth, birthLayer) in plan)
        {
            // Same invented depth as the bucket has until the build is maxDepth tall: the seeded entries are
            // all layer 0 claiming ever greater depths below it. Walking down them finds the first layer
            // again and again, so a wall seemed to carry on 30mm deep under a part only 9.5mm tall. Report
            // the depth the slice really lies at, and hand the bottom layer out once.
            double actual = Math.Min(depth, _height[layerIndex] - _height[birthLayer]);
            if (result.Count > 0 && actual >= result[^1].Item1 - 1e-9)
                continue;
            result.Add((actual, _layers[birthLayer]));
        }
        return result;
    }

    /// <summary>
    /// The depth bucket's ladder without its geometry: the depth of every entry BuildDepthLayerBucket returns,
    /// in the same order and after the same clamping and trimming, with the layer its window starts at. The
    /// entry's region is exactly the set of points inside every layer from that birth layer up to this one,
    /// which is all a grid needs to reproduce it - see GridRayCaster.
    /// </summary>
    public List<(double depth, int birthLayer)> BucketLevels(int layerIndex)
    {
        var plan = _bucketPlan[layerIndex];
        var result = new List<(double, int)>(plan.Length);
        foreach (var (depth, birthLayer) in plan)
        {
            double actual = Math.Min(depth, _height[layerIndex] - _height[birthLayer]);
            if (result.Count == 0 || actual < result[^1].Item1 - 1e-9)
                result.Add((actual, birthLayer));
        }
        return result;
    }

    /// <summary>The raw slices of BuildRawSlices without their geometry: depth and the layer each one is.</summary>
    public List<(double depth, int layer)> SliceLevels(int layerIndex)
    {
        var plan = _slicePlan[layerIndex];
        var result = new List<(double, int)>(plan.Length);
        foreach (var (depth, birthLayer) in plan)
        {
            double actual = Math.Min(depth, _height[layerIndex] - _height[birthLayer]);
            if (result.Count > 0 && actual >= result[^1].Item1 - 1e-9)
                continue;
            result.Add((actual, birthLayer));
        }
        return result;
    }

    /// <summary>
    /// Only the two entries of the depth bucket the fully stable check reads: the one nearest probeDepth -
    /// chosen exactly as SimplifiedRayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint chooses it from
    /// the full bucket - and the top layer. A handful of intersections instead of the whole ladder.
    /// </summary>
    public List<(double, Paths64)> BuildProbeBucket(int layerIndex, double probeDepth)
    {
        var levels = BucketLevels(layerIndex);
        int chosen = -1;
        double smallestDeviation = double.MaxValue;
        for (int i = 0; i < levels.Count; i++)
        {
            if (levels[i].depth <= 0)
                continue;
            double deviation = Math.Abs(levels[i].depth - probeDepth);
            if (deviation >= smallestDeviation)
                continue;
            smallestDeviation = deviation;
            chosen = i;
        }

        var result = new List<(double, Paths64)>(2);
        if (chosen >= 0)
        {
            Paths64 running = _layers[layerIndex];
            for (int j = layerIndex - 1; j >= levels[chosen].birthLayer && running.Count > 0; j--)
                running = Intersect(running, _layers[j]);
            result.Add((levels[chosen].depth, running));
        }
        result.Add((0.0, _layers[layerIndex]));
        return result;
    }

    private static Paths64 Intersect(Paths64 subject, Paths64 clip)
    {
        var clipper = new Clipper64();
        clipper.AddSubject(subject);
        clipper.AddClip(clip);
        var solution = new Paths64();
        clipper.Execute(ClipType.Intersection, FillRule.NonZero, solution);
        return solution;
    }

    // Keeps the ladder no finer than the requested resolution, anchored at the deepest entry and always
    // keeping the top layer - see the note in LayerIntersectionTracker.RemoveCoarsenedLayers for why the
    // walk runs from the deep end.
    private static void Coarsen(List<(double depth, int birthLayer)> entries, List<(double, double)> depth2Resolution)
    {
        var coarsenFlags = new bool[entries.Count];
        int lastNonRemovedIndex = 0;
        for (int i = 1; i < entries.Count - 1; i++)
        {
            double currentDepth = entries[i].depth;
            double resolution = depth2Resolution.Last().Item1 > currentDepth
                ? depth2Resolution.First(t => t.Item1 >= currentDepth).Item2
                : depth2Resolution.Last().Item2;

            if (entries[lastNonRemovedIndex].depth - currentDepth < resolution)
                coarsenFlags[i] = true;
            else
                lastNonRemovedIndex = i;
        }

        for (int i = entries.Count - 1; i >= 0; i--)
        {
            if (coarsenFlags[i])
                entries.RemoveAt(i);
        }
    }
}
