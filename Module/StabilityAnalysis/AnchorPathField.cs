using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// The anchor path distance of every cell of the newest analysed layer: the shortest horizontal length of a path
/// through material from the cell down to the probe depth below it - or, while the part is not yet that tall, down
/// to the first layer on the plate. The path moves sideways within a layer, at the cost of the distance, and down
/// from a cell onto the same cell of the layer below, for free; never up. A cell with no such path - free floating -
/// has none (infinity). Where a straight column of material reaches the probe depth the distance is 0; on a 45
/// degree wall it is about the wall's own sideways shift; in the middle of a bridge it is half the span.
///
/// Fed one analysed layer after another, from the plate up. It keeps the layers of the probe window on its own
/// grid, and for each of them the distance to the current bottom of the window. Adding a layer moves that bottom up
/// with it, which can only shorten the paths: the new bottom's cells drop to 0 and the decrease is carried up layer
/// by layer, only where it changes something. The new layer then takes its distances from the one below it.
///
/// Sideways moves go to the 16 cells around a cell - straight, diagonal and knight's moves - and only through
/// material: a diagonal or knight's move needs the cells it passes over to be material too. The path is then within
/// a few percent of the straight-line length through the layer's material.
///
/// Every cell also carries its path anchor: the cell of the window's bottom its shortest path reaches, handed on with
/// the distance - see LayerDistances.AnchorNear. Of paths exactly as long, the one to the anchor of the smaller index:
/// an arbitrary but fixed choice. Distance and anchor are one value, ordered by the distance and then the anchor, so
/// the field comes out the same whatever order its parallel rounds and the bottom's moves lower its cells in.
/// </summary>
public sealed class AnchorPathField
{
    private readonly double _x0, _y0, _cell, _mmPerUnit, _probeDepthMm;
    private readonly int _nx, _ny;

    // The layers from the bottom of the window up, the newest last.
    private readonly List<Slice> _slices = new();
    private readonly bool _touched;
    private readonly double _bottomStepMm;

    /// <param name="minXmm">The grid's corner and extent, in mm: everything the layers will cover.</param>
    /// <param name="cellMm">The grid's cell size in mm.</param>
    /// <param name="mmPerUnit">The layers' coordinate unit in mm (Clipper units).</param>
    /// <param name="bottomStepMm">
    /// How far the window's bottom has to fall behind before it moves up: the depth ladder's resolution at the probe
    /// depth, which cannot tell the probe depth any finer. Carrying the bottom's move up through the window is the
    /// costly part - on GMPPU every move changed 5 to 15 million cells - so it is done that much less often, and the
    /// probe depth is at most one step deeper. 0 moves it with every layer.
    /// </param>
    /// <param name="touchedCells">
    /// Whether a cell is material where the layer touches it, rather than only where the layer covers its centre - see
    /// StabilityAnalysisSettings.AnchorPathTouchedCells.
    /// </param>
    public AnchorPathField(double minXmm, double minYmm, double maxXmm, double maxYmm, double cellMm, double mmPerUnit, double probeDepthMm,
        double bottomStepMm = 0, bool touchedCells = false)
    {
        _bottomStepMm = bottomStepMm;
        _touched = touchedCells;
        _cell = cellMm;
        _x0 = minXmm - cellMm;
        _y0 = minYmm - cellMm;
        _nx = (int)Math.Ceiling((maxXmm - minXmm) / cellMm) + 2;
        _ny = (int)Math.Ceiling((maxYmm - minYmm) / cellMm) + 2;
        _mmPerUnit = mmPerUnit;
        _probeDepthMm = probeDepthMm;
    }

    /// <summary>Where Add spends its time, if set.</summary>
    public PerformanceProfile? Profile { get; set; }

    private IDisposable? Measure(string stage) => Profile?.Measure(stage);

    /// <summary>
    /// Adds the next analysed layer at its height in mm, moves the window's bottom up with it, and computes the new
    /// layer's anchor path distances.
    /// </summary>
    public void Add(Paths64 layer, double heightMm)
    {
        Slice slice;
        using (Measure("  field: rasterize"))
        {
            var (cells, edgePoints) = Rasterize(layer);
            slice = new Slice(cells, heightMm, edgePoints);
        }
        _slices.Add(slice);
        _searchBest = null; // sized for the window as it was
        if (_slices.Count == 1)
        {
            SelfAnchors(slice); // on the plate
            return;
        }

        // The bottom of the window: the newest layer at least the probe depth below the new one, or the first
        // layer while the part is shorter than that - moved up only once it is a bottom step behind.
        int bottom = 0;
        for (int k = _slices.Count - 1; k >= 0; k--)
            if (_slices[k].Height <= heightMm - _probeDepthMm + 1e-9)
            {
                bottom = k;
                break;
            }
        if (bottom > 0 && _slices[bottom].Height >= _slices[0].Height + _bottomStepMm - 1e-9)
        {
            _slices.RemoveRange(0, bottom);
            using (Measure("  field: bottom move"))
                DropToZero(_slices[0]);
        }
        if (_slices.Count == 1)
            return;

        using (Measure("  field: seed"))
            Seed(slice, _slices[^2]);
        using (Measure("  field: spread"))
            Spread(slice, Enumerable.Range(0, slice.Cells.Count).Where(s => !float.IsPositiveInfinity(DistanceOf(slice.Path[s]))));
    }

    /// <summary>The newest layer's anchor path distance at a point, in mm; infinity off material or free floating.</summary>
    public float DistanceAt(double xMm, double yMm)
    {
        var slice = _slices[^1];
        int s = slice.Cells.Slot(CellX(xMm), CellY(yMm));
        return s < 0 ? float.PositiveInfinity : DistanceOf(slice.Path[s]);
    }

    /// <summary>
    /// The newest layer's distances as they are now, apart from the field: the bottom moves of the layers added later
    /// still lower the field's own. Lets the field run ahead of whoever reads it.
    /// </summary>
    public LayerDistances NewestLayerDistances()
    {
        var slice = _slices[^1];
        var distance = new float[slice.Path.Length];
        var anchor = new int[slice.Path.Length];
        for (int s = 0; s < slice.Path.Length; s++)
            (distance[s], anchor[s]) = (DistanceOf(slice.Path[s]), AnchorOf(slice.Path[s]));
        return new LayerDistances(this, slice.Cells, distance, anchor, slice.Height, _slices[0].Height, _slices[0].EdgePoints);
    }

    /// <summary>One layer's anchor path distances, as NewestLayerDistances took them.</summary>
    public sealed class LayerDistances
    {
        private readonly AnchorPathField _field;
        private readonly SliceCells _cells;
        private readonly float[] _distance;

        /// <summary>The layer's height, mm.</summary>
        public double Height { get; }

        /// <summary>The height the distances reach down to: the bottom of the window then, mm.</summary>
        public double BottomHeight { get; }

        private readonly int[] _anchor;

        // The window bottom's cells that are material only where the layer touches them, each with a point of the
        // layer's edge inside it - see Slice.EdgePoints: where such a cell is an anchor, that point is where it is.
        private readonly IReadOnlyDictionary<int, (double x, double y)>? _bottomEdgePoints;

        internal LayerDistances(AnchorPathField field, SliceCells cells, float[] distance, int[] anchor, double height, double bottomHeight,
            IReadOnlyDictionary<int, (double x, double y)>? bottomEdgePoints)
        {
            _field = field;
            _cells = cells;
            _distance = distance;
            _anchor = anchor;
            Height = height;
            BottomHeight = bottomHeight;
            _bottomEdgePoints = bottomEdgePoints;
        }

        /// <summary>
        /// DistanceAt, or where the point's cell holds no material - a point right on the layer's edge - the shortest of
        /// the cells around it.
        /// </summary>
        public float DistanceNear(double xMm, double yMm)
        {
            int ix = _field.CellX(xMm), iy = _field.CellY(yMm);
            int s = _cells.Slot(ix, iy);
            if (s >= 0)
                return _distance[s];
            float best = float.PositiveInfinity;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++)
                    if ((s = _cells.Slot(ix + dx, iy + dy)) >= 0)
                        best = Math.Min(best, _distance[s]);
            return best;
        }

        /// <summary>The anchor path distance at a point, in mm; infinity off material or free floating.</summary>
        public float DistanceAt(double xMm, double yMm)
        {
            int s = _cells.Slot(_field.CellX(xMm), _field.CellY(yMm));
            return s < 0 ? float.PositiveInfinity : _distance[s];
        }

        /// <summary>Whether the layer has a cell at a point, mm: material there, as the field takes it.</summary>
        public bool HasCell(double xMm, double yMm) => _cells.Slot(_field.CellX(xMm), _field.CellY(yMm)) >= 0;

        /// <summary>The field's cell a point lies in, its column and row.</summary>
        public (int x, int y) CellAt(double xMm, double yMm) => (_field.CellX(xMm), _field.CellY(yMm));

        // Two path distances are the same to the rounding their float sums carry: a path of length d takes at most d / cell
        // steps, and each step's sum is rounded by up to a unit in the last place of d.
        private bool Same(float a, float b)
        {
            float d = Math.Max(a, b);
            return Math.Abs(a - b) <= d / _field._cell * (MathF.BitIncrement(d) - d);
        }

        /// <summary>
        /// The way a point's shortest path takes across this layer, each cell's centre in mm: from the point's cell - or
        /// as DistanceNear, the nearest cell around it - sideways as long as a step lies on a shortest path, to the cell
        /// where it drops to the layer below: where the field below, where given, is no longer there, or no step is
        /// shorter. Of steps alike, the one going furthest. Empty where the point has no path.
        /// </summary>
        public List<(double x, double y)> WayAcross(double xMm, double yMm, LayerDistances? below)
        {
            var way = new List<(double x, double y)>();
            int ix0 = _field.CellX(xMm), iy0 = _field.CellY(yMm);
            int s = _cells.Slot(ix0, iy0);
            if (s < 0)
            {
                float nearest = float.PositiveInfinity;
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int t = _cells.Slot(ix0 + dx, iy0 + dy);
                        if (t >= 0 && _distance[t] < nearest) { nearest = _distance[t]; s = t; }
                    }
            }
            if (s < 0 || float.IsPositiveInfinity(_distance[s]))
                return way;
            double cell = _field._cell;
            var around = new (int slot, float cost)[16];
            while (true)
            {
                var (ix, iy) = _cells.CellOf(s);
                double cx = _field._x0 + (ix + 0.5) * cell, cy = _field._y0 + (iy + 0.5) * cell;
                way.Add((cx, cy));
                float here = _distance[s];
                // dropping is free: where the layer below is as short from here, the path goes down
                if (below != null && below.DistanceAt(cx, cy) is var down && (down <= here || Same(down, here)))
                    return way;
                int next = -1;
                float best = here;
                int n = _field.Neighbours(_cells, ix, iy, around);
                for (int a = 0; a < n; a++)
                {
                    var (m, cost) = around[a];
                    float via = _distance[m] + cost;
                    if (_distance[m] < best && (via <= here || Same(via, here)))
                        (next, best) = (m, _distance[m]);
                }
                if (next < 0)
                    return way;
                s = next;
            }
        }

        /// <summary>
        /// The path anchor of a point: where its shortest path reaches the window's bottom, mm - the centre of that cell,
        /// or where the bottom layer only touches the cell, the point of its edge inside the cell nearest the centre: the
        /// centre of such a cell can lie half a cell off the part, and on the cut end of a half dome a line toward it ran
        /// out across the cut face. As DistanceNear, the nearest cell around a point off material; null where there is no
        /// path.
        /// </summary>
        public (double x, double y)? AnchorNear(double xMm, double yMm)
        {
            int ix = _field.CellX(xMm), iy = _field.CellY(yMm);
            int s = _cells.Slot(ix, iy);
            if (s < 0)
            {
                float best = float.PositiveInfinity;
                for (int dy = -1; dy <= 1; dy++)
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int t = _cells.Slot(ix + dx, iy + dy);
                        if (t >= 0 && _distance[t] < best) { best = _distance[t]; s = t; }
                    }
            }
            if (s < 0 || _anchor[s] < 0)
                return null;
            int a = _anchor[s];
            if (_bottomEdgePoints != null && _bottomEdgePoints.TryGetValue(a, out var onEdge))
                return onEdge;
            return (_field._x0 + (a % _field._nx + 0.5) * _field._cell, _field._y0 + (a / _field._nx + 0.5) * _field._cell);
        }
    }

    /// <summary>Every cell of the newest layer: its centre in mm and its anchor path distance.</summary>
    public IEnumerable<(double x, double y, float distance)> NewestLayer()
    {
        var slice = _slices[^1];
        for (int s = 0; s < slice.Cells.Count; s++)
        {
            var (ix, iy) = slice.Cells.CellOf(s);
            yield return (_x0 + (ix + 0.5) * _cell, _y0 + (iy + 0.5) * _cell, DistanceOf(slice.Path[s]));
        }
    }

    /// <summary>
    /// The anchor path distance at a point of the newest layer the slow way, for checking: a shortest path search
    /// over every cell of every layer in the window at once, the same moves, nothing kept from earlier layers.
    /// </summary>
    public float BruteForceAt(double xMm, double yMm) => SearchAt(xMm, yMm, float.PositiveInfinity, out _);

    /// <summary>
    /// The anchor path distance at a point of the newest layer by searching from it: the shortest path search of
    /// BruteForceAt, but given up once every path left is longer than the cutoff - the point's own classic anchor
    /// distance, say, which only a shorter path would matter against. Infinity then. Exact below the cutoff.
    /// </summary>
    /// <param name="visited">How many cells the search looked at.</param>
    public float SearchAt(double xMm, double yMm, float cutoff, out int visited)
    {
        visited = 0;
        int top = _slices.Count - 1;
        int start = _slices[top].Cells.Slot(CellX(xMm), CellY(yMm));
        if (start < 0)
            return float.PositiveInfinity;
        if (top == 0)
            return 0;
        if (_searchBest == null)
        {
            _searchBest = new float[_slices.Count][];
            for (int k = 0; k < _searchBest.Length; k++)
            {
                _searchBest[k] = new float[_slices[k].Cells.Count];
                Array.Fill(_searchBest[k], float.PositiveInfinity);
            }
        }
        var best = _searchBest;
        var touched = new List<(int k, int s)>();
        var queue = new PriorityQueue<(int k, int s), float>();
        void Reach(int k, int s, float d)
        {
            if (float.IsPositiveInfinity(best[k][s]))
                touched.Add((k, s));
            best[k][s] = d;
            queue.Enqueue((k, s), d);
        }
        float result = float.PositiveInfinity;
        Reach(top, start, 0);
        while (queue.TryDequeue(out var node, out float d))
        {
            var (k, s) = node;
            if (best[k][s] < d)
                continue;
            if (d > cutoff)
                break;
            visited++;
            if (k == 0)
            {
                result = d;
                break;
            }
            var cells = _slices[k].Cells;
            var (ix, iy) = cells.CellOf(s);
            int below = _slices[k - 1].Cells.Slot(ix, iy);
            if (below >= 0 && d < best[k - 1][below])
                Reach(k - 1, below, d);
            int around = Neighbours(cells, ix, iy);
            for (int a = 0; a < around; a++)
            {
                var (n, cost) = _around[a];
                if (d + cost < best[k][n])
                    Reach(k, n, d + cost);
            }
        }
        foreach (var (k, s) in touched)
            best[k][s] = float.PositiveInfinity;
        return result;
    }

    // SearchAt's distances over the whole window, kept between searches and reset to infinity where it went.
    private float[][]? _searchBest;

    // ---------------------------------------------------------------------------------------------------------

    private sealed class Slice
    {
        public readonly SliceCells Cells;
        public readonly double Height;
        // Each cell's anchor path distance and path anchor in one - see Pack.
        public readonly long[] Path;
        // The cells that are material only because the layer touches them - their centres lie off it - each with the
        // point of the layer's edge inside it nearest its centre, mm, by the cell packed as an anchor is; null where
        // only centres count.
        public readonly IReadOnlyDictionary<int, (double x, double y)>? EdgePoints;

        public Slice(SliceCells cells, double height, IReadOnlyDictionary<int, (double x, double y)>? edgePoints)
        {
            Cells = cells;
            Height = height;
            EdgePoints = edgePoints;
            Path = new long[cells.Count];
            Array.Fill(Path, Unreached);
        }
    }

    // A cell's path as one value: its distance's bits above - a distance is never negative, so they order as the
    // distance does - and its path anchor below, the bottom's cell as ix + iy * nx, unsigned so that none (-1) comes
    // last. Lower is the shorter path, or of two as long the one to the smaller anchor.
    private static long Pack(float distance, int anchor) => ((long)BitConverter.SingleToInt32Bits(distance) << 32) | (uint)anchor;
    private static float DistanceOf(long path) => BitConverter.Int32BitsToSingle((int)(path >> 32));
    private static int AnchorOf(long path) => (int)(uint)path;
    private static readonly long Unreached = Pack(float.PositiveInfinity, -1);

    // The new layer starts from the layer below wherever it stands on it: the same distance, the step down being free.
    private static void Seed(Slice slice, Slice below)
    {
        for (int s = 0; s < slice.Cells.Count; s++)
        {
            var (ix, iy) = slice.Cells.CellOf(s);
            int b = below.Cells.Slot(ix, iy);
            if (b >= 0)
                slice.Path[s] = below.Path[b];
        }
    }

    // Every cell of the bottom is its own path anchor.
    private void SelfAnchors(Slice slice)
    {
        for (int s = 0; s < slice.Cells.Count; s++)
        {
            var (ix, iy) = slice.Cells.CellOf(s);
            slice.Path[s] = Pack(0, ix + iy * _nx);
        }
    }

    // Below this many cells to spread from, one thread's Dijkstra is quicker than parallel rounds.
    private const int ParallelSpreadCells = 4096;

    // Shortest paths through the layer from the given cells, whose distances are set, lowering only; returns every
    // cell lowered, the given ones included.
    private List<int> Spread(Slice slice, IEnumerable<int> from)
    {
        var start = from as List<int> ?? from.ToList();
        return start.Count < ParallelSpreadCells ? Dijkstra(slice, start) : Rounds(slice, start);
    }

    /// <summary>
    /// The same shortest paths as Dijkstra, on all cores: every round, all cells whose distance has just dropped pass
    /// the drop on to their neighbours at once, until nothing drops any more. A cell may be lowered more than once,
    /// so it does more work, but the paths it ends with are the shortest - the same as Dijkstra's to rounding - and of
    /// paths as long the one to the smaller anchor, whichever thread gets there first.
    /// </summary>
    private List<int> Rounds(Slice slice, List<int> start)
    {
        int n = slice.Cells.Count;
        var lowered = new List<int>(start);
        // Marks kept from one call to the next, never cleared: a cell is in lowered when its mark is this call's, and in
        // the next frontier when its mark is this round's. Fresh arrays for every call were most of what a bottom move
        // allocated, one layer of the window after another.
        if (_inLowered.Length < n)
        {
            _inLowered = new int[Math.Max(n, 2 * _inLowered.Length)];
            _inNext = new int[_inLowered.Length];
            _call = _round = 0;
        }
        var inLowered = _inLowered;
        var inNext = _inNext;
        int thisCall = ++_call;
        foreach (int s in start)
            inLowered[s] = thisCall;
        var path = slice.Path;
        var frontier = start;
        while (frontier.Count > 0)
        {
            int round = ++_round;
            var next = new System.Collections.Concurrent.ConcurrentBag<List<int>>();
            var newlyLowered = new System.Collections.Concurrent.ConcurrentBag<List<int>>();
            Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, frontier.Count, Math.Max(256, frontier.Count / (4 * Environment.ProcessorCount))),
                () => (next: new List<int>(), low: new List<int>(), around: new (int, float)[16]),
                (range, _, local) =>
                {
                    for (int f = range.Item1; f < range.Item2; f++)
                    {
                        int c = frontier[f];
                        long here = Volatile.Read(ref path[c]);
                        float d = DistanceOf(here);
                        int anchor = AnchorOf(here);
                        var (ix, iy) = slice.Cells.CellOf(c);
                        int count = Neighbours(slice.Cells, ix, iy, local.around);
                        for (int a = 0; a < count; a++)
                        {
                            var (m, cost) = local.around[a];
                            if (LowerTo(ref path[m], Pack(d + cost, anchor)))
                            {
                                if (Interlocked.Exchange(ref inNext[m], round) != round)
                                    local.next.Add(m);
                                if (Interlocked.Exchange(ref inLowered[m], thisCall) != thisCall)
                                    local.low.Add(m);
                            }
                        }
                    }
                    return local;
                },
                local => { next.Add(local.next); newlyLowered.Add(local.low); });
            frontier = next.SelectMany(l => l).ToList();
            foreach (var l in newlyLowered)
                lowered.AddRange(l);
        }
        return lowered;
    }

    // Rounds' marks, by slot, and the last call and round that marked them.
    private int[] _inLowered = Array.Empty<int>(), _inNext = Array.Empty<int>();
    private int _call, _round;

    // Lowers a cell's path to value if that is lower - see Pack - safely against other threads; whether it did.
    private static bool LowerTo(ref long target, long value)
    {
        while (true)
        {
            long current = Volatile.Read(ref target);
            if (current <= value)
                return false;
            if (Interlocked.CompareExchange(ref target, value, current) == current)
                return true;
        }
    }

    // Dijkstra from the given cells.
    private List<int> Dijkstra(Slice slice, List<int> start)
    {
        var lowered = new List<int>();
        var queue = new PriorityQueue<int, long>();
        foreach (int s in start)
        {
            queue.Enqueue(s, slice.Path[s]);
            lowered.Add(s);
        }
        var seen = new HashSet<int>(lowered);
        while (queue.TryDequeue(out int s, out long here))
        {
            if (slice.Path[s] < here)
                continue;
            float d = DistanceOf(here);
            int anchor = AnchorOf(here);
            var (ix, iy) = slice.Cells.CellOf(s);
            int around = Neighbours(slice.Cells, ix, iy);
            for (int a = 0; a < around; a++)
            {
                var (n, cost) = _around[a];
                long np = Pack(d + cost, anchor);
                if (np >= slice.Path[n])
                    continue;
                slice.Path[n] = np;
                queue.Enqueue(n, np);
                if (seen.Add(n))
                    lowered.Add(n);
            }
        }
        return lowered;
    }

    // The window's bottom moved up to this layer: all of it is now the bottom, and every path that reaches it is
    // done. Carries the decrease up through the window.
    private void DropToZero(Slice bottom)
    {
        var lowered = new List<int>();
        for (int s = 0; s < bottom.Cells.Count; s++)
        {
            var (bx, by) = bottom.Cells.CellOf(s);
            long self = Pack(0, bx + by * _nx);
            if (bottom.Path[s] != self)
            {
                bottom.Path[s] = self;
                lowered.Add(s);
            }
        }
        // up to the layer below the newest, which takes its distances from that one afterwards
        for (int k = 1; k < _slices.Count - 1 && lowered.Count > 0; k++)
        {
            var below = _slices[k - 1];
            var slice = _slices[k];
            var lowering = lowered;
            // each cell below lowers at most the one cell above it, so the threads never meet
            var from = new System.Collections.Concurrent.ConcurrentBag<List<int>>();
            Parallel.ForEach(System.Collections.Concurrent.Partitioner.Create(0, lowering.Count, Math.Max(1024, lowering.Count / (4 * Environment.ProcessorCount) + 1)),
                () => new List<int>(),
                (range, _, local) =>
                {
                    for (int f = range.Item1; f < range.Item2; f++)
                    {
                        int b = lowering[f];
                        var (ix, iy) = below.Cells.CellOf(b);
                        int s = slice.Cells.Slot(ix, iy);
                        if (s >= 0 && below.Path[b] < slice.Path[s])
                        {
                            slice.Path[s] = below.Path[b];
                            local.Add(s);
                        }
                    }
                    return local;
                },
                local => from.Add(local));
            lowered = Spread(slice, from.SelectMany(l => l).ToList());
        }
    }

    // Straight, diagonal and knight's moves to material, through material: into the buffer, how many.
    private readonly (int slot, float cost)[] _around = new (int, float)[16];
    private int Neighbours(SliceCells cells, int ix, int iy) => Neighbours(cells, ix, iy, _around);
    private int Neighbours(SliceCells cells, int ix, int iy, (int slot, float cost)[] _around)
    {
        float straight = (float)_cell, diagonal = (float)(_cell * Math.Sqrt(2)), knight = (float)(_cell * Math.Sqrt(5));
        int count = 0, n;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            if ((n = cells.Slot(ix + sx, iy)) >= 0) _around[count++] = (n, straight);
            if ((n = cells.Slot(ix, iy + sx)) >= 0) _around[count++] = (n, straight);
        }
        for (int sx = -1; sx <= 1; sx += 2)
        {
            bool side = cells.Slot(ix + sx, iy) >= 0;
            for (int sy = -1; sy <= 1; sy += 2)
            {
                bool up = cells.Slot(ix, iy + sy) >= 0;
                int corner = cells.Slot(ix + sx, iy + sy);
                if (corner < 0)
                    continue; // every diagonal and knight's move towards this corner passes it
                if (side && up)
                    _around[count++] = (corner, diagonal);
                if (side && (n = cells.Slot(ix + 2 * sx, iy + sy)) >= 0)
                    _around[count++] = (n, knight);
                if (up && (n = cells.Slot(ix + sx, iy + 2 * sy)) >= 0)
                    _around[count++] = (n, knight);
            }
        }
        return count;
    }

    private int CellX(double xMm) => (int)Math.Floor((xMm - _x0) / _cell);
    private int CellY(double yMm) => (int)Math.Floor((yMm - _y0) / _cell);

    // The cells whose centres lie inside the layer (non-zero winding), row by row - with touchedCells, every cell the
    // layer touches, and for those whose centres lie off it a point of its edge inside them - see Slice.EdgePoints.
    private (SliceCells cells, IReadOnlyDictionary<int, (double x, double y)>? edgePoints) Rasterize(Paths64 layer)
    {
        var edges = new List<(double x1, double y1, double x2, double y2)>();
        foreach (var path in layer)
            for (int k = 0; k < path.Count; k++)
            {
                var a = path[k];
                var b = path[(k + 1) % path.Count];
                if (a.Y != b.Y)
                    edges.Add((a.X * _mmPerUnit, a.Y * _mmPerUnit, b.X * _mmPerUnit, b.Y * _mmPerUnit));
            }
        // each edge listed at the rows whose centre line it crosses
        var atRow = new List<int>?[_ny];
        for (int e = 0; e < edges.Count; e++)
        {
            var (_, y1, _, y2) = edges[e];
            int r0 = Math.Max(0, (int)Math.Ceiling((Math.Min(y1, y2) - _y0) / _cell - 0.5));
            int r1 = Math.Min(_ny - 1, (int)Math.Floor((Math.Max(y1, y2) - _y0) / _cell - 0.5));
            for (int r = r0; r <= r1; r++)
                (atRow[r] ??= new List<int>()).Add(e);
        }
        var rows = new List<(int x0, int x1)>[_ny];
        var crossings = new List<(double x, int w)>();
        for (int iy = 0; iy < _ny; iy++)
        {
            if (atRow[iy] == null)
                continue;
            double y = _y0 + (iy + 0.5) * _cell;
            crossings.Clear();
            foreach (int e in atRow[iy]!)
            {
                var (x1, y1, x2, y2) = edges[e];
                if ((y1 <= y) != (y2 <= y))
                    crossings.Add((x1 + (y - y1) * (x2 - x1) / (y2 - y1), y2 > y1 ? 1 : -1));
            }
            if (crossings.Count < 2)
                continue;
            crossings.Sort((p, q) => p.x.CompareTo(q.x));
            int winding = 0;
            for (int k = 0; k < crossings.Count - 1; k++)
            {
                winding += crossings[k].w;
                if (winding == 0)
                    continue;
                int c0 = Math.Max(0, (int)Math.Ceiling((crossings[k].x - _x0) / _cell - 0.5));
                int c1 = Math.Min(_nx - 1, (int)Math.Ceiling((crossings[k + 1].x - _x0) / _cell - 0.5) - 1);
                if (c1 < c0)
                    continue;
                var row = rows[iy] ??= new List<(int, int)>();
                if (row.Count > 0 && row[^1].x1 >= c0 - 1)
                    row[^1] = (row[^1].x0, Math.Max(row[^1].x1, c1));
                else
                    row.Add((c0, c1));
            }
        }
        var edgePoints = _touched ? AddEdgeCells(layer, rows) : null;
        return (new SliceCells(rows), edgePoints);
    }

    // Adds every cell an edge of the layer passes through: with the cells whose centres lie inside, every cell the
    // layer touches. Walks each edge cell by cell, crossing one cell boundary at a time. Returns, for every cell it
    // adds whose centre lies off the layer, the point of the layer's edge inside the cell nearest its centre.
    private Dictionary<int, (double x, double y)> AddEdgeCells(Paths64 layer, List<(int x0, int x1)>[] rows)
    {
        var extra = new List<int>?[_ny];
        var edgePoints = new Dictionary<int, (double x, double y)>();
        var nearest = new Dictionary<int, double>();
        bool CentreInside(int ix, int iy)
        {
            if (rows[iy] is { } row)
                foreach (var (c0, c1) in row)
                    if (ix >= c0 && ix <= c1)
                        return true;
            return false;
        }
        // in grid units: the segment's part inside the cell's square, and on it the point nearest the cell's centre
        void Mark(int ix, int iy, double gx1, double gy1, double gx2, double gy2)
        {
            if (ix < 0 || ix >= _nx || iy < 0 || iy >= _ny)
                return;
            (extra[iy] ??= new List<int>()).Add(ix);
            if (CentreInside(ix, iy))
                return;
            double dx = gx2 - gx1, dy = gy2 - gy1, t0 = 0, t1 = 1;
            foreach (var (p, q) in new[] { (-dx, gx1 - ix), (dx, ix + 1 - gx1), (-dy, gy1 - iy), (dy, iy + 1 - gy1) })
            {
                if (p == 0)
                    continue;
                double r = q / p;
                if (p < 0) t0 = Math.Max(t0, r); else t1 = Math.Min(t1, r);
            }
            double cx = ix + 0.5, cy = iy + 0.5, lengthSqr = dx * dx + dy * dy;
            double t = lengthSqr > 0 ? ((cx - gx1) * dx + (cy - gy1) * dy) / lengthSqr : 0;
            t = t0 <= t1 ? Math.Clamp(t, t0, t1) : Math.Clamp(t, 0, 1);
            double px = Math.Clamp(gx1 + t * dx, ix, ix + 1), py = Math.Clamp(gy1 + t * dy, iy, iy + 1);
            double off = (px - cx) * (px - cx) + (py - cy) * (py - cy);
            int key = ix + iy * _nx;
            if (!nearest.TryGetValue(key, out double was) || off < was)
            {
                nearest[key] = off;
                edgePoints[key] = (_x0 + px * _cell, _y0 + py * _cell);
            }
        }
        foreach (var path in layer)
            for (int k = 0; k < path.Count; k++)
            {
                var a = path[k];
                var b = path[(k + 1) % path.Count];
                double gx1 = (a.X * _mmPerUnit - _x0) / _cell, gy1 = (a.Y * _mmPerUnit - _y0) / _cell;
                double gx2 = (b.X * _mmPerUnit - _x0) / _cell, gy2 = (b.Y * _mmPerUnit - _y0) / _cell;
                int ix = (int)Math.Floor(gx1), iy = (int)Math.Floor(gy1);
                int ex = (int)Math.Floor(gx2), ey = (int)Math.Floor(gy2);
                double dx = gx2 - gx1, dy = gy2 - gy1;
                int sx = Math.Sign(dx), sy = Math.Sign(dy);
                double tx = sx == 0 ? double.PositiveInfinity : ((sx > 0 ? ix + 1 : ix) - gx1) / dx;
                double ty = sy == 0 ? double.PositiveInfinity : ((sy > 0 ? iy + 1 : iy) - gy1) / dy;
                double stepX = sx == 0 ? double.PositiveInfinity : Math.Abs(1 / dx);
                double stepY = sy == 0 ? double.PositiveInfinity : Math.Abs(1 / dy);
                Mark(ix, iy, gx1, gy1, gx2, gy2);
                for (int guard = Math.Abs(ex - ix) + Math.Abs(ey - iy); guard > 0 && (ix != ex || iy != ey); guard--)
                {
                    if (tx < ty)
                    {
                        ix += sx;
                        tx += stepX;
                    }
                    else
                    {
                        iy += sy;
                        ty += stepY;
                    }
                    Mark(ix, iy, gx1, gy1, gx2, gy2);
                }
            }
        for (int iy = 0; iy < _ny; iy++)
        {
            if (extra[iy] == null)
                continue;
            var stretches = new List<(int x0, int x1)>(rows[iy] ?? new List<(int, int)>());
            foreach (int ix in extra[iy]!)
                stretches.Add((ix, ix));
            stretches.Sort((p, q) => p.x0.CompareTo(q.x0));
            var merged = new List<(int x0, int x1)>();
            foreach (var (c0, c1) in stretches)
                if (merged.Count > 0 && merged[^1].x1 >= c0 - 1)
                    merged[^1] = (merged[^1].x0, Math.Max(merged[^1].x1, c1));
                else
                    merged.Add((c0, c1));
            rows[iy] = merged;
        }
        return edgePoints;
    }

    /// <summary>
    /// One layer's material cells as stretches per row, each cell numbered: which cell a slot is, and which slot a
    /// cell is, by a binary search in its row.
    /// </summary>
    internal sealed class SliceCells
    {
        private readonly int[] _rowFirst; // per row, its first stretch
        private readonly int[] _x0, _x1, _firstSlot;
        private readonly int[] _cellX, _cellY;

        public int Count => _cellX.Length;

        public SliceCells(List<(int x0, int x1)>[] rows)
        {
            _rowFirst = new int[rows.Length + 1];
            var x0 = new List<int>();
            var x1 = new List<int>();
            var first = new List<int>();
            var cx = new List<int>();
            var cy = new List<int>();
            for (int iy = 0; iy < rows.Length; iy++)
            {
                _rowFirst[iy] = x0.Count;
                if (rows[iy] == null)
                    continue;
                foreach (var (a, b) in rows[iy])
                {
                    x0.Add(a);
                    x1.Add(b);
                    first.Add(cx.Count);
                    for (int ix = a; ix <= b; ix++)
                    {
                        cx.Add(ix);
                        cy.Add(iy);
                    }
                }
            }
            _rowFirst[rows.Length] = x0.Count;
            _x0 = x0.ToArray();
            _x1 = x1.ToArray();
            _firstSlot = first.ToArray();
            _cellX = cx.ToArray();
            _cellY = cy.ToArray();
        }

        public (int ix, int iy) CellOf(int slot) => (_cellX[slot], _cellY[slot]);

        public int Slot(int ix, int iy)
        {
            if (iy < 0 || iy >= _rowFirst.Length - 1)
                return -1;
            int lo = _rowFirst[iy], hi = _rowFirst[iy + 1] - 1;
            while (lo <= hi)
            {
                int mid = (lo + hi) >> 1;
                if (ix < _x0[mid])
                    hi = mid - 1;
                else if (ix > _x1[mid])
                    lo = mid + 1;
                else
                    return _firstSlot[mid] + ix - _x0[mid];
            }
            return -1;
        }
    }
}
