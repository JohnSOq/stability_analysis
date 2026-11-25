using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// Per-cell layer history of the whole build, on a regular grid: for every cell the last layer it was inside
/// and how many consecutive layers ended there. Updated one layer at a time, it holds everything the graded
/// levels and the slices of GradedLevels describe with polygons:
///
///  - a cell lies in the level whose window starts at layer b, as seen from top layer L, exactly when
///    it was inside every layer from b to L - its last layer is L and its run is at least L - b + 1;
///  - a cell lies in the slice of layer j when j falls within its most recent run.
///
/// The second is only the most recent run of each cell: a column that was material, then empty, then
/// material again - over a closed cavity, say - forgets the older stretch and only keeps a flag that there was
/// one. Nothing that decides a result is read off the cells alone, though: the layer probe takes every such
/// boundary from the layers' own contours, and the cells only say where to look.
///
/// Coordinates are Clipper units, as everywhere in the analysis.
///
/// A ray reads the cells it passes one after another, in x and y alike, so the map is laid out for that: a
/// cell's last layer and run share one int, and the cells are stored in 8 x 8 tiles, so that a ray's next
/// cell is mostly in memory it has just touched rather than a whole row away.
/// </summary>
public sealed class DepthMap
{
    public readonly double OriginX, OriginY, Cell;
    public readonly int Nx, Ny;

    // Per cell (last layer + 1) << LastShift | run; 0 for
    // a cell never inside a layer. See Index for the layout of the cells.
    internal readonly int[] Cells;

    // The previous layer's stretches of cells per row, each with its region - its piece being _previousFirstNode
    // plus that: what the next layer stands on.
    private List<(int c0, int c1, int region)>?[] _previousSpans = Array.Empty<List<(int, int, int)>?>();
    private int _previousFirstNode;

    // The pieces of material printed so far, joined wherever one stands on another: a union-find over one node
    // per region of every layer, node 0 being the build plate.
    private readonly List<int> _parent = new() { 0 };
    private bool[] _regionReachesPlate = Array.Empty<bool>();
    private int[] _regionIndex = Array.Empty<int>();

    internal const int RunBits = 13;
    internal const int RunMask = (1 << RunBits) - 1;     // runs are held up to this; deeper than any level reaches
    internal const int LastShift = RunBits;
    private const int TileShift = 3, TileMask = (1 << TileShift) - 1;
    private readonly int _tilesX;

    private const long MaxCells = 400_000_000;

    private DepthMap(double originX, double originY, double cell, int nx, int ny)
    {
        OriginX = originX;
        OriginY = originY;
        Cell = cell;
        Nx = nx;
        Ny = ny;
        _tilesX = (nx + TileMask) >> TileShift;
        int tilesY = (ny + TileMask) >> TileShift;
        Cells = new int[(long)_tilesX * tilesY << (2 * TileShift)];
    }

    /// <summary>Where the cell at (ix, iy), both inside the map, is held in Cells.</summary>
    internal int Index(int ix, int iy) =>
        ((((iy >> TileShift) * _tilesX + (ix >> TileShift)) << TileShift | (iy & TileMask)) << TileShift) | (ix & TileMask);

    internal static int LastOf(int cell) => (cell >> LastShift) - 1;
    internal static int RunOf(int cell) => cell & RunMask;

    internal static int Pack(int last, int run) => (last + 1) << LastShift | Math.Min(run, RunMask);

    // Adds the pieces of the stretches in this row that overlap cells lo..hi; whether there were any.
    private static bool StandsOn(List<(int c0, int c1, int region)>? row, int lo, int hi, int firstNode, HashSet<int> pieces)
    {
        if (row == null)
            return false;
        bool any = false;
        foreach (var (c0, c1, region) in row)
        {
            if (c0 > hi) break;
            if (c1 < lo) continue;
            pieces.Add(firstNode + region);
            any = true;
        }
        return any;
    }

    private int Find(int node)
    {
        while (_parent[node] != node)
            node = _parent[node] = _parent[_parent[node]];
        return node;
    }

    private void Union(int a, int b)
    {
        a = Find(a); b = Find(b);
        if (a == b) return;
        // the plate stays the root, so reaching it is a single lookup
        if (b == 0) _parent[a] = 0; else _parent[b] = a;
    }

    /// <summary>
    /// Whether the region of the layer added last, by its LayerRegion.Index, is joined to the build plate through
    /// the material printed so far - by any path, sideways, down, up and down again. A region printed in mid-air
    /// is not, until some later layer bridges it to material that is.
    /// </summary>
    public bool RegionReachesPlate(int regionIndex)
    {
        int k = Array.IndexOf(_regionIndex, regionIndex);
        return k < 0 || _regionReachesPlate[k];
    }

    /// <summary>Where Add spends its time, if set.</summary>
    public PerformanceProfile? Profile { get; set; }

    // The layers added since the cells were last written, oldest first, each with its stretches per row.
    private readonly List<(int layer, List<(int c0, int c1, int region)>?[] spans)> _pendingCells = new();

    /// <summary>
    /// Writes the cells of every layer added with deferCells since, as if one layer after another: every cell extends
    /// or restarts its run. A cell inside all of them - most are, the layers lying a few micrometres apart - takes
    /// them all in one write; the others one layer at a time, in order.
    /// </summary>
    public void ApplyDeferredCells()
    {
        if (_pendingCells.Count == 0)
            return;
        using var timer = Profile?.Measure("  map: cells");
        int count = _pendingCells.Count;
        int firstLayer = _pendingCells[0].layer, lastLayer = _pendingCells[^1].layer;
        bool consecutive = lastLayer - firstLayer == count - 1;
        Parallel.For(0, Ny, () => (common: new List<(int c0, int c1)>(), next: new List<(int c0, int c1)>()), (iy, _, local) =>
        {
            // the stretches of the row inside every layer
            var common = local.common;
            common.Clear();
            for (int k = 0; k < count && consecutive; k++)
            {
                var row = _pendingCells[k].spans[iy];
                if (row == null)
                {
                    common.Clear();
                    break;
                }
                if (k == 0)
                    foreach (var (c0, c1, _) in row)
                        common.Add((c0, c1));
                else
                {
                    IntersectSpans(common, row, local.next);
                    (common, local.next) = (local.next, common);
                }
                if (common.Count == 0)
                    break;
            }

            foreach (var (c0, c1) in common)
                for (int ix = c0; ix <= c1; ix++)
                {
                    int c = Index(ix, iy);
                    int held = Cells[c];
                    bool continues = LastOf(held) == firstLayer - 1;
                    Cells[c] = Pack(lastLayer, continues ? RunOf(held) + count : count);
                }

            foreach (var (layerIndex, spans) in _pendingCells)
            {
                var row = spans[iy];
                if (row == null)
                    continue;
                int m = 0; // the first common stretch that may still overlap
                foreach (var (c0, c1, _) in row)
                {
                    int ix = c0;
                    while (ix <= c1)
                    {
                        while (m < common.Count && common[m].c1 < ix)
                            m++;
                        if (m < common.Count && common[m].c0 <= ix)
                        {
                            ix = common[m].c1 + 1; // written above
                            continue;
                        }
                        int end = m < common.Count ? Math.Min(c1, common[m].c0 - 1) : c1;
                        for (; ix <= end; ix++)
                        {
                            int c = Index(ix, iy);
                            int held = Cells[c];
                            bool continues = LastOf(held) == layerIndex - 1;
                            Cells[c] = Pack(layerIndex, continues ? RunOf(held) + 1 : 1);
                        }
                    }
                }
            }
            local.common = common;
            return local;
        }, _ => { });
        _pendingCells.Clear();
    }

    // The stretches in both, sorted and apart as they are, into result.
    private static void IntersectSpans(List<(int c0, int c1)> spans, List<(int c0, int c1, int region)> row, List<(int c0, int c1)> result)
    {
        result.Clear();
        int a = 0, b = 0;
        while (a < spans.Count && b < row.Count)
        {
            int lo = Math.Max(spans[a].c0, row[b].c0), hi = Math.Min(spans[a].c1, row[b].c1);
            if (lo <= hi)
                result.Add((lo, hi));
            if (spans[a].c1 < row[b].c1) a++; else b++;
        }
    }

    /// <summary>The packed value of a cell whose last layer is this one, the rest aside: for testing Cells[i] >>
    /// LastShift.</summary>
    internal static int LastKey(int layer) => layer + 1;

    /// <summary>A grid over every layer's extent at the requested cell size, coarsened only if it would not
    /// fit.</summary>
    /// <summary>The corners of the box round every layer, in their units; min above max where they are all empty.</summary>
    internal static (long minX, long minY, long maxX, long maxY) Bounds(IEnumerable<Paths64> layers)
    {
        long minX = long.MaxValue, minY = long.MaxValue, maxX = long.MinValue, maxY = long.MinValue;
        foreach (var layer in layers)
            foreach (var path in layer)
                foreach (var p in path)
                {
                    minX = Math.Min(minX, p.X); maxX = Math.Max(maxX, p.X);
                    minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y);
                }
        return (minX, minY, maxX, maxY);
    }

    public static DepthMap Create(IReadOnlyList<Paths64> layers, double cellUnits)
    {
        var (minX, minY, maxX, maxY) = Bounds(layers);
        if (minX > maxX)
            return new DepthMap(0, 0, cellUnits, 1, 1);

        double margin = 2 * cellUnits;
        double width = maxX - minX + 2 * margin, height = maxY - minY + 2 * margin;
        double cell = cellUnits;
        while ((long)Math.Ceiling(width / cell) * (long)Math.Ceiling(height / cell) > MaxCells)
            cell *= 1.25;
        return new DepthMap(minX - margin, minY - margin, cell, (int)Math.Ceiling(width / cell), (int)Math.Ceiling(height / cell));
    }

    /// <summary>
    /// Adds layer layerIndex: every cell whose centre is inside it (non-zero winding) extends or restarts its run.
    /// Each of the layer's regions - a closed contour with its holes - becomes a piece of material, joined to every
    /// piece of the layer below it stands on anywhere, or to the plate if the layer lies on it. Standing on is
    /// taken within a cell where a stretch of the region stands on nothing directly, so a joint thinner than a
    /// cell still holds.
    /// </summary>
    /// <param name="deferCells">
    /// Leave the cells as they are until ApplyDeferredCells: the regions and what they reach are up to date, but the
    /// cells are not. Writing every layer's cells over a large part was most of the time Add took, every layer
    /// streaming the whole map through memory, while only the analysed layers read them.
    /// </param>
    public void Add(int layerIndex, Paths64 layer, bool onPlate, bool deferCells = false)
    {
        var regionsTimer = Profile?.Measure("  map: regions");
        var regions = LayerRegion.Of(layer);
        regionsTimer?.Dispose();
        var edgesTimer = Profile?.Measure("  map: edges");
        int firstNode = _parent.Count;
        for (int r = 0; r < regions.Count; r++)
            _parent.Add(firstNode + r);

        var edges = new List<(double x1, double y1, double x2, double y2, int region)>();
        for (int r = 0; r < regions.Count; r++)
            foreach (var path in regions[r].ContourAndHoles)
                for (int k = 0; k < path.Count; k++)
                {
                    var a = path[k];
                    var b = path[(k + 1) % path.Count];
                    if (a.Y != b.Y)
                        edges.Add((a.X, a.Y, b.X, b.Y, r));
                }

        // Edges bucketed by blocks of rows, so a row only looks at the edges that can cross it.
        const int rowsPerBlock = 32;
        int blocks = (Ny + rowsPerBlock - 1) / rowsPerBlock;
        var blockEdges = new List<int>[blocks];
        for (int e = 0; e < edges.Count; e++)
        {
            var (_, y1, _, y2, _) = edges[e];
            int r0 = Math.Max(0, (int)Math.Floor((Math.Min(y1, y2) - OriginY) / Cell - 0.5));
            int r1 = Math.Min(Ny - 1, (int)Math.Ceiling((Math.Max(y1, y2) - OriginY) / Cell - 0.5));
            for (int bIndex = r0 / rowsPerBlock; bIndex <= r1 / rowsPerBlock; bIndex++)
                (blockEdges[bIndex] ??= new List<int>()).Add(e);
        }

        edgesTimer?.Dispose();
        var spansTimer = Profile?.Measure("  map: spans");
        // 1: the stretches of cells the layer covers in every row, each with its region - that of the contour it
        //    starts at - and, per region, the pieces of the layer below it stands on anywhere: the stretches of the
        //    layer below it overlaps in its row, or, where it overlaps none, within a cell in the rows beside it
        //    - so a joint thinner than a cell still holds
        var spans = new List<(int c0, int c1, int region)>?[Ny];
        var previous = _previousSpans.Length == Ny ? _previousSpans : null;
        int previousFirstNode = _previousFirstNode;
        var standsOn = new HashSet<int>[regions.Count];
        Parallel.For(0, blocks, () => (crossings: new List<(double x, int w, int region)>(), below: new HashSet<int>?[regions.Count]), (block, _, local) =>
        {
            var (crossings, belowByRegion) = local;
            var candidates = blockEdges[block];
            if (candidates == null)
                return local;
            int rowEnd = Math.Min(Ny, (block + 1) * rowsPerBlock);
            for (int iy = block * rowsPerBlock; iy < rowEnd; iy++)
            {
                double y = OriginY + (iy + 0.5) * Cell;
                crossings.Clear();
                foreach (int e in candidates)
                {
                    var (x1, y1, x2, y2, region) = edges[e];
                    if ((y1 <= y) == (y2 <= y))
                        continue;
                    crossings.Add((x1 + (y - y1) * (x2 - x1) / (y2 - y1), y2 > y1 ? 1 : -1, region));
                }
                if (crossings.Count < 2)
                    continue;
                crossings.Sort((p, q) => p.x.CompareTo(q.x));

                List<(int, int, int)>? row = null;
                int winding = 0;
                for (int k = 0; k < crossings.Count - 1; k++)
                {
                    winding += crossings[k].w;
                    if (winding == 0)
                        continue;
                    int c0 = Math.Max(0, (int)Math.Ceiling((crossings[k].x - OriginX) / Cell - 0.5));
                    int c1 = Math.Min(Nx - 1, (int)Math.Ceiling((crossings[k + 1].x - OriginX) / Cell - 0.5) - 1);
                    if (c1 < c0)
                        continue;
                    int region = crossings[k].region;
                    if (previous != null && !onPlate)
                    {
                        var below = belowByRegion[region] ??= new HashSet<int>();
                        if (!StandsOn(previous[iy], c0 - 1, c1 + 1, previousFirstNode, below))
                        {
                            if (iy > 0) StandsOn(previous[iy - 1], c0 - 1, c1 + 1, previousFirstNode, below);
                            if (iy < Ny - 1) StandsOn(previous[iy + 1], c0 - 1, c1 + 1, previousFirstNode, below);
                        }
                    }
                    (row ??= new List<(int, int, int)>()).Add((c0, c1, region));
                }
                spans[iy] = row;
            }
            return local;
        }, local =>
        {
            lock (standsOn)
                for (int r = 0; r < regions.Count; r++)
                    if (local.below[r] != null)
                        (standsOn[r] ??= new HashSet<int>()).UnionWith(local.below[r]!);
        });

        spansTimer?.Dispose();
        var unionTimer = Profile?.Measure("  map: union");
        // 2: join each region to what it stands on - one cell of it on connected material connects all of it -
        //    and regions that overlap one another in this layer (outers left unmerged) to each other
        for (int r = 0; r < regions.Count; r++)
        {
            if (onPlate)
                Union(0, firstNode + r);
            if (standsOn[r] != null)
                foreach (int piece in standsOn[r])
                    Union(piece, firstNode + r);
        }
        for (int iy = 0; iy < Ny; iy++)
        {
            var row = spans[iy];
            if (row == null)
                continue;
            for (int k = 1; k < row.Count; k++)
                if (row[k - 1].c1 >= row[k].c0 - 1 && row[k - 1].region != row[k].region)
                    Union(firstNode + row[k - 1].region, firstNode + row[k].region);
        }

        unionTimer?.Dispose();
        // 3: the cells themselves - now, or with deferCells once ApplyDeferredCells is called
        _pendingCells.Add((layerIndex, spans));
        if (!deferCells)
            ApplyDeferredCells();
        using var plateTimer = Profile?.Measure("  map: plate");
        _previousSpans = spans;
        _previousFirstNode = firstNode;

        // as of this layer: which of its regions reach the plate. A region no cell centre lies in - a sliver at
        // the very tip of a finger - stands on nothing the cells can show, so it is not called floating either.
        var covered = new bool[regions.Count];
        foreach (var row in spans)
            if (row != null)
                foreach (var (_, _, region) in row)
                    covered[region] = true;
        _regionIndex = regions.Select(r => r.Index).ToArray();
        _regionReachesPlate = new bool[regions.Count];
        for (int r = 0; r < regions.Count; r++)
            _regionReachesPlate[r] = !covered[r] || Find(firstNode + r) == 0;
    }
}
