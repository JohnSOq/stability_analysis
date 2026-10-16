using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// The depth ladder of every top layer: its levels, and the raw slices under it.
///
/// The ladder level at depth d is the intersection of every layer from d below up to and including the top
/// layer - a sliding window of slices that all end at the same place. Which depths the ladder has depends only on
/// the layer thicknesses, so it is planned for every layer up front; GridRayCaster holds each level as its depth
/// and the layer its window starts at, and finds its region on the depth map. Only the fully stable check
/// intersects the slices - for the one level it reads, see BuildProbeLevels.
///
/// A level's window takes in EVERY layer it spans - the depth resolution decides which depths are levels, never
/// which layers are multiplied in, so a single thin layer still constrains every window that spans it.
/// </summary>
public sealed class DepthLadderBuilder
{
    private readonly IReadOnlyList<Paths64> _layers;

    // Per layer index, the ladder as (depth, the layer the entry's window starts at), deepest first. Holding
    // the window start rather than depth/thickness matters for the first layers of a build: the tracker this
    // replaces seeded every entry with layer 0, so until the build is deeper than MaxDepth an entry's content
    // is the window [0, L] whatever depth it claims.
    private readonly (double depth, int birthLayer)[][] _ladderPlan;
    private readonly (double depth, int birthLayer)[][] _slicePlan;

    // Top of each layer above the plate. An entry born at layer b and read at layer L spans exactly
    // _height[L] - _height[b] of real material, whatever depth the ladder has accumulated for it.
    private readonly double[] _height;

    /// <param name="layers">All layers of the job, bottom first.</param>
    /// <param name="layerThicknesses">Thickness of each layer, same indexing as <paramref name="layers"/>.</param>
    public DepthLadderBuilder(IReadOnlyList<Paths64> layers, IReadOnlyList<double> layerThicknesses,
        double maxDepth, List<(double, double)> depth2Resolution)
    {
        _layers = layers;
        _ladderPlan = new (double, int)[layers.Count][];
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
        var ladder = new List<(double depth, int birthLayer)>();
        var slices = new List<(double depth, int birthLayer)>();

        double initialThickness = layerThicknesses[0];
        int seeded = (int)Math.Ceiling(maxDepth / initialThickness) + 1;
        for (int i = 0; i < seeded; i++)
        {
            ladder.Insert(0, (i * initialThickness, 0));
            slices.Insert(0, (i * initialThickness, 0));
        }
        Coarsen(ladder, depth2Resolution);
        _ladderPlan[0] = ladder.ToArray();
        _slicePlan[0] = slices.ToArray();

        for (int layerIndex = 1; layerIndex < layers.Count; layerIndex++)
        {
            double thickness = layerThicknesses[layerIndex];

            if (ladder[0].depth + thickness > maxDepth)
                ladder.RemoveAt(0);
            for (int i = 0; i < ladder.Count; i++)
                ladder[i] = (ladder[i].depth + thickness, ladder[i].birthLayer);
            ladder.Add((0.0, layerIndex));

            // The slices are never coarsened: the connectivity walk steps down one layer at a time.
            if (slices.Count > 0 && slices[0].depth + thickness > maxDepth)
                slices.RemoveAt(0);
            for (int i = 0; i < slices.Count; i++)
                slices[i] = (slices[i].depth + thickness, slices[i].birthLayer);
            slices.Add((0.0, layerIndex));

            Coarsen(ladder, depth2Resolution);

            _ladderPlan[layerIndex] = ladder.ToArray();
            _slicePlan[layerIndex] = slices.ToArray();
        }
    }

    /// <summary>
    /// The depth ladder's levels for this top layer, deepest first, the last being the layer itself at depth 0: each
    /// level's depth and the layer its window starts at. Its region is exactly the set of points inside every layer
    /// from that birth layer up to this one - see GridRayCaster.
    ///
    /// The ladder is seeded with levels reaching maxDepth, so until the build is that tall a level claims more depth
    /// than lies beneath it - and all of those hold the same window, the whole part so far. Reporting the claimed
    /// depth invents material: a point 2.64mm above the plate came back anchored at 5.91mm. Worse, identical windows
    /// at several depths mean a ray reaches them all at one distance, which is indistinguishable from a vertical wall
    /// and fabricates a cliff. So each level reports the depth its window really spans, and of a run of levels clamped
    /// onto one depth only the deepest is kept, the ladder strictly decreasing.
    /// </summary>
    public List<(double depth, int birthLayer)> LadderLevels(int layerIndex)
    {
        var plan = _ladderPlan[layerIndex];
        var result = new List<(double, int)>(plan.Length);
        foreach (var (depth, birthLayer) in plan)
        {
            double actual = Math.Min(depth, _height[layerIndex] - _height[birthLayer]);
            if (result.Count == 0 || actual < result[^1].Item1 - 1e-9)
                result.Add((actual, birthLayer));
        }
        return result;
    }

    /// <summary>
    /// The raw slices under this top layer, un-intersected, deepest first - what the walk down a tilted wall steps
    /// through: the depth of each and the layer it is. The same clamping as LadderLevels: the seeded slices are all
    /// layer 0 claiming ever greater depths below it, and walking down them found the first layer again and again,
    /// so a wall seemed to carry on 30mm deep under a part only 9.5mm tall. Each slice reports the depth it really
    /// lies at, and the bottom layer is handed out once.
    /// </summary>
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
    /// Only the two levels of the depth ladder the fully stable check reads, as polygons: the one nearest
    /// probeDepth - see ParallelStabilityAnalyser.PlaceAnalysisPoint - and the top layer.
    /// </summary>
    public List<(double, Paths64)> BuildProbeLevels(int layerIndex, double probeDepth)
    {
        var levels = LadderLevels(layerIndex);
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
