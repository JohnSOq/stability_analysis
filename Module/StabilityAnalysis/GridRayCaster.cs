using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// Per-cell layer history of the whole build, on a regular grid: for every cell the last layer it was inside
/// and how many consecutive layers ended there. Updated one layer at a time, it holds everything the depth
/// ladder and the raw slices of DepthLadderBuilder describe with polygons:
///
///  - a cell lies in the ladder entry whose window starts at layer b, as seen from top layer L, exactly when
///    it was inside every layer from b to L - its last layer is L and its run is at least L - b + 1;
///  - a cell lies in the raw slice of layer j when j falls within its most recent run.
///
/// The second is only the most recent run of each cell: a column that was material, then empty, then
/// material again - over a closed cavity, say - forgets the older stretch and only keeps a flag that there was
/// one. Nothing that decides a result is read off the cells alone, though: the grid caster takes every such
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

    // Per cell (last layer + 1) << LastShift | EarlierBit if it held material before its current run | run; 0 for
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
    internal const int RunMask = (1 << RunBits) - 1;     // runs are held up to this; deeper than any ladder reaches
    internal const int EarlierBit = 1 << RunBits;
    internal const int LastShift = RunBits + 1;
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

    /// <summary>
    /// Whether the cell held material before its current run: material, a gap, material again. Of the older
    /// stretch nothing else is kept - so where a slice below such a gap matters, it has to be looked at on the
    /// layer itself.
    /// </summary>
    internal static bool HadEarlier(int cell) => (cell & EarlierBit) != 0;

    internal static int Pack(int last, int run, bool earlier) => (last + 1) << LastShift | (earlier ? EarlierBit : 0) | Math.Min(run, RunMask);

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
                    Cells[c] = Pack(lastLayer, continues ? RunOf(held) + count : count, continues ? HadEarlier(held) : held != 0);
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
                            Cells[c] = Pack(layerIndex, continues ? RunOf(held) + 1 : 1, continues ? HadEarlier(held) : held != 0);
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

    /// <summary>The packed value of a cell whose last layer is this one, the rest aside: for testing Cells[i] >> LastShift.</summary>
    internal static int LastKey(int layer) => layer + 1;

    /// <summary>A grid over every layer's extent at the requested cell size, coarsened only if it would not fit.</summary>
    public static DepthMap Create(IReadOnlyList<Paths64> layers, double cellUnits)
    {
        long minX = long.MaxValue, minY = long.MaxValue, maxX = long.MinValue, maxY = long.MinValue;
        foreach (var layer in layers)
            foreach (var path in layer)
                foreach (var p in path)
                {
                    minX = Math.Min(minX, p.X); maxX = Math.Max(maxX, p.X);
                    minY = Math.Min(minY, p.Y); maxY = Math.Max(maxY, p.Y);
                }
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
        var regions = LayerRegion.CreateConnectionRegions(layer);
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

/// <summary>
/// The boundary edges of a region - a top layer region, or a whole raw layer - bucketed on a coarse grid, for
/// exact ray and point queries without clipping: where a ray crosses the boundary next and which way, and
/// whether a point is inside.
/// </summary>
public sealed class EdgeGrid
{
    private readonly double[] _x1, _y1, _x2, _y2;
    private readonly double _ox, _oy, _cell;
    private readonly int _nx, _ny;
    private readonly int[] _start, _items;
    private readonly int _orientation;      // sign of the enclosed area: which side of an edge the material is on

    public EdgeGrid(Paths64 paths)
    {
        var edges = new List<(double, double, double, double)>();
        double minX = double.MaxValue, minY = double.MaxValue, maxX = double.MinValue, maxY = double.MinValue;
        foreach (var path in paths)
            for (int k = 0; k < path.Count; k++)
            {
                var a = path[k];
                var b = path[(k + 1) % path.Count];
                if (a.X == b.X && a.Y == b.Y)
                    continue;
                edges.Add((a.X, a.Y, b.X, b.Y));
                minX = Math.Min(minX, Math.Min(a.X, b.X)); maxX = Math.Max(maxX, Math.Max(a.X, b.X));
                minY = Math.Min(minY, Math.Min(a.Y, b.Y)); maxY = Math.Max(maxY, Math.Max(a.Y, b.Y));
            }
        int n = edges.Count;
        _x1 = new double[n]; _y1 = new double[n]; _x2 = new double[n]; _y2 = new double[n];
        double area = 0;
        for (int e = 0; e < n; e++)
        {
            (_x1[e], _y1[e], _x2[e], _y2[e]) = edges[e];
            area += _x1[e] * _y2[e] - _x2[e] * _y1[e];
        }
        _orientation = area >= 0 ? 1 : -1;
        if (n == 0)
        {
            _nx = _ny = 1; _cell = 1; _start = new int[2]; _items = Array.Empty<int>();
            return;
        }

        // About two edges per occupied cell, and a few cells per edge overall: the index is dense, and a fine
        // one over a large sparse layer would cost megabytes for every layer held.
        double extent = Math.Max(maxX - minX, maxY - minY);
        double perimeter = 0;
        for (int e = 0; e < n; e++)
            perimeter += Math.Sqrt((_x2[e] - _x1[e]) * (_x2[e] - _x1[e]) + (_y2[e] - _y1[e]) * (_y2[e] - _y1[e]));
        _cell = Math.Max(Math.Max(perimeter / n * 2, extent / 1024), Math.Sqrt((maxX - minX) * (maxY - minY) / (4.0 * n)));
        _ox = minX - _cell;
        _oy = minY - _cell;
        _nx = (int)Math.Ceiling((maxX - _ox) / _cell) + 2;
        _ny = (int)Math.Ceiling((maxY - _oy) / _cell) + 2;

        var counts = new int[_nx * _ny + 1];
        void ForCells(int e, Action<int> act)
        {
            int cx0 = CellX(Math.Min(_x1[e], _x2[e])), cx1 = CellX(Math.Max(_x1[e], _x2[e]));
            int cy0 = CellY(Math.Min(_y1[e], _y2[e])), cy1 = CellY(Math.Max(_y1[e], _y2[e]));
            for (int cy = cy0; cy <= cy1; cy++)
                for (int cx = cx0; cx <= cx1; cx++)
                    act(cy * _nx + cx);
        }
        for (int e = 0; e < n; e++)
            ForCells(e, c => counts[c + 1]++);
        for (int c = 0; c < _nx * _ny; c++)
            counts[c + 1] += counts[c];
        _start = (int[])counts.Clone();
        _items = new int[counts[_nx * _ny]];
        var fill = (int[])counts.Clone();
        for (int e = 0; e < n; e++)
        {
            int edge = e;
            ForCells(e, c => _items[fill[c]++] = edge);
        }
    }

    private int CellX(double x) => Math.Clamp((int)Math.Floor((x - _ox) / _cell), 0, _nx - 1);
    private int CellY(double y) => Math.Clamp((int)Math.Floor((y - _oy) / _cell), 0, _ny - 1);

    /// <summary>Non-zero winding of the point, counted along the ray to +x; each edge is counted in the one cell its crossing falls in.</summary>
    public bool Inside(double px, double py)
    {
        int cy = CellY(py);
        if (py < _oy || py > _oy + _ny * _cell)
            return false;
        int winding = 0;
        for (int cx = CellX(px); cx < _nx; cx++)
        {
            int c = cy * _nx + cx;
            for (int k = _start[c]; k < _start[c + 1]; k++)
            {
                int e = _items[k];
                double y1 = _y1[e], y2 = _y2[e];
                if ((y1 <= py) == (y2 <= py))
                    continue;
                double x = Math.Clamp(_x1[e] + (py - y1) * (_x2[e] - _x1[e]) / (y2 - y1), Math.Min(_x1[e], _x2[e]), Math.Max(_x1[e], _x2[e]));
                // The cell by CellX, as the edges were filed: bounds taken as _ox + cx * _cell round differently, and
                // an edge on a cell boundary - the layer's leftmost, which the grid's origin puts on one - fell
                // outside both cells and was never counted.
                if (x <= px || CellX(x) != cx)
                    continue;
                winding += y2 > y1 ? 1 : -1;
            }
        }
        return winding != 0;
    }

    /// <summary>
    /// Distance along the ray from (px, py) in direction (dx, dy), unit length, to the first boundary edge it
    /// crosses, or maxLength if none. Cells are visited in ray order and a crossing is only accepted in the cell
    /// it lies in, so the first cell with one holds the nearest.
    /// </summary>
    public double FirstCrossing(double px, double py, double dx, double dy, double maxLength) =>
        Crossing(px, py, dx, dy, maxLength, false, out _);

    /// <summary>
    /// Distance along the ray to the first boundary it crosses, +infinity if none within maxLength, and whether
    /// the ray passes into the region there or out of it.
    /// </summary>
    public double NextCrossing(double px, double py, double dx, double dy, double maxLength, out bool entering)
    {
        double t = Crossing(px, py, dx, dy, maxLength, false, out entering);
        return t < maxLength ? t : double.PositiveInfinity;
    }

    /// <summary>
    /// Distance along the ray to where it first passes from outside the region into it, or +infinity if it
    /// does not within maxLength. Crossings on the way out are passed over.
    /// </summary>
    public double FirstEntry(double px, double py, double dx, double dy, double maxLength)
    {
        double t = Crossing(px, py, dx, dy, maxLength, true, out _);
        return t < maxLength ? t : double.PositiveInfinity;
    }

    private double Crossing(double px, double py, double dx, double dy, double maxLength, bool enteringOnly, out bool entering)
    {
        entering = false;
        int cx = (int)Math.Floor((px - _ox) / _cell), cy = (int)Math.Floor((py - _oy) / _cell);
        int stepX = dx > 0 ? 1 : -1, stepY = dy > 0 ? 1 : -1;
        double tMaxX = dx != 0 ? ((_ox + (cx + (dx > 0 ? 1 : 0)) * _cell) - px) / dx : double.PositiveInfinity;
        double tMaxY = dy != 0 ? ((_oy + (cy + (dy > 0 ? 1 : 0)) * _cell) - py) / dy : double.PositiveInfinity;
        double tDeltaX = dx != 0 ? _cell / Math.Abs(dx) : double.PositiveInfinity;
        double tDeltaY = dy != 0 ? _cell / Math.Abs(dy) : double.PositiveInfinity;
        double tEnter = 0;
        const double eps = 1e-6;
        // A boundary through the start itself is passed over - it is where the ray already is - unless only the
        // way in is asked for: a start on a boundary the ray goes in through counts as inside, as Clipper has it.
        double minT = enteringOnly ? -eps : eps;

        while (tEnter <= maxLength)
        {
            double tLeave = Math.Min(tMaxX, tMaxY);
            if (cx >= 0 && cy >= 0 && cx < _nx && cy < _ny)
            {
                int c = cy * _nx + cx;
                // The nearest crossing in the cell - but where the ray passes through a vertex both edges meeting
                // there cross it at once: on the same side of the ray they only touch the boundary, one going out
                // and one coming in, and cancel; on opposite sides they are one crossing. So crossings at the same
                // distance are taken together, by which way they go on balance.
                double passed = double.NegativeInfinity;
                while (true)
                {
                    double best = double.PositiveInfinity;
                    for (int k = _start[c]; k < _start[c + 1]; k++)
                    {
                        double t = EdgeCrossing(_items[k], px, py, dx, dy, out _);
                        if (t > minT && t > passed + eps && t >= tEnter - eps && t <= tLeave + eps && t < best)
                            best = t;
                    }
                    if (double.IsPositiveInfinity(best))
                        break;
                    int net = 0;
                    for (int k = _start[c]; k < _start[c + 1]; k++)
                    {
                        double t = EdgeCrossing(_items[k], px, py, dx, dy, out double denom);
                        if (Math.Abs(t - best) <= eps)
                            net += denom * _orientation < 0 ? 1 : -1;
                    }
                    // A ray that starts on a vertex has no before to balance against: whether it goes in there is
                    // what lies just ahead of the start.
                    if (net == 0 && enteringOnly && Math.Abs(best) <= eps && Inside(px + dx * StepOffStart, py + dy * StepOffStart))
                        net = 1;
                    if (net != 0 && !(enteringOnly && net < 0))
                    {
                        entering = net > 0;
                        return best <= maxLength ? best : maxLength;
                    }
                    passed = best;
                }
            }
            else if ((cx < 0 && stepX < 0) || (cy < 0 && stepY < 0) || (cx >= _nx && stepX > 0) || (cy >= _ny && stepY > 0))
            {
                return maxLength; // left the grid for good
            }

            if (tMaxX < tMaxY) { cx += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
            else { cy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
        }
        return maxLength;
    }

    // How far along a ray starting on a vertex the region is looked at to see whether the ray goes in (units).
    private const double StepOffStart = 0.01;

    // Where the ray crosses edge e - distance along it, +infinity if it misses the edge or runs along it - and
    // the cross product of ray and edge, whose sign says which way it crosses.
    private double EdgeCrossing(int e, double px, double py, double dx, double dy, out double denom)
    {
        double ex = _x2[e] - _x1[e], ey = _y2[e] - _y1[e];
        denom = dx * ey - dy * ex;
        if (denom == 0)
            return double.PositiveInfinity;
        double wx = _x1[e] - px, wy = _y1[e] - py;
        double u = (wx * dy - wy * dx) / denom;
        if (u < 0 || u > 1)
            return double.PositiveInfinity;
        return (wx * ey - wy * ex) / denom;
    }
}

/// <summary>
/// The ray casts for one analysed layer, on a DepthMap: every analysis point's fan of rays, where each ray's taper
/// ends, the walk down tilted walls slice by slice, and the long fans of the shrinkage factorization. One march
/// along a ray gives it everything about depth at once - for every level of the depth ladder, where the ray first
/// enters it - and the ray's depth and anchor, the ramp end and the depth profile samples are read off that.
///
/// The cells only say roughly where things happen: every boundary that decides a result - a ray's exit, where it
/// enters a level, where a slice walked down begins and ends - is taken from the layers' own edges, so the grid's
/// resolution does not show in the results.
/// </summary>
public sealed class GridRayCaster
{
    private readonly DepthMap _map;
    private readonly int _layer;
    private readonly double _mmPerUnit;
    private readonly double[] _levelDepth;      // deepest first, the top layer (0) last
    private readonly int[] _levelRun;           // run length each level requires: the layers from its birth layer up
    private readonly int[] _levelBirth;
    private readonly Func<int, EdgeGrid>? _layerGrid;   // a raw layer's boundary, for everything decided exactly
    private readonly double[] _sliceDepth;      // raw slices, deepest first
    private readonly int[] _sliceLayer;
    private readonly Dictionary<int, EdgeGrid> _edgeGrids = new();
    private readonly object _edgeGridLock = new();

    public GridRayCaster(DepthMap map, int layer, IReadOnlyList<(double depth, int birthLayer)> levels,
        IReadOnlyList<(double depth, int layer)> slices, double mmPerUnit, Func<int, EdgeGrid>? layerGrid = null)
    {
        _layerGrid = layerGrid;
        _levelBirth = levels.Select(l => l.birthLayer).ToArray();
        _map = map;
        _layer = layer;
        _mmPerUnit = mmPerUnit;
        _levelDepth = levels.Select(l => l.depth).ToArray();
        _levelRun = levels.Select(l => layer - l.birthLayer + 1).ToArray();
        _sliceDepth = slices.Select(s => s.depth).ToArray();
        _sliceLayer = slices.Select(s => s.layer).ToArray();
    }

    // How close two stretches along a ray have to be to count as touching when read off the cells alone - with
    // no layer boundaries to hand, or to find roughly where a slice begins. A cell's centre can be a few cells
    // off where a boundary at a shallow angle to the ray crosses it; on the boundaries themselves the polygon
    // caster's SliceContactToleranceMm applies.
    private double ContactTolerance => Math.Max(RayGeometry.SliceContactToleranceMm, 3 * _map.Cell * _mmPerUnit);

    /// <summary>
    /// How far any march along a ray may go, in mm: the depth map's diagonal. The map covers the whole part, so no
    /// ray inside it - in the top layer or walking down below it - is longer, and a ray ends where the part does:
    /// at the contour, or where its walk stops. This bounds nothing the model sees; it keeps a march finite that
    /// leaves the grid without crossing a boundary. Until 2026-10-15 rays were capped at 100mm instead, which cut short
    /// the mid region of every ray running further than that, and lost the anchor of any lever longer than it.
    /// </summary>
    private double RayBoundMm => Math.Sqrt((double)_map.Nx * _map.Nx + (double)_map.Ny * _map.Ny) * _map.Cell * _mmPerUnit;

    /// <summary>Edge grids of the top layer's regions built beforehand, by region index - see EdgeGridOf.</summary>
    internal void UseRegionEdgeGrids(IReadOnlyDictionary<int, EdgeGrid> grids)
    {
        lock (_edgeGridLock)
            foreach (var (index, grid) in grids)
                _edgeGrids[index] = grid;
    }

    private EdgeGrid EdgeGridOf(LayerRegion region)
    {
        lock (_edgeGridLock)
        {
            if (!_edgeGrids.TryGetValue(region.Index, out var grid))
                _edgeGrids[region.Index] = grid = new EdgeGrid(region.ContourAndHoles);
            return grid;
        }
    }

    // Neighbouring cells whose runs differ by more than this sit astride a cliff rather than a slope.
    private const double JumpRuns = 2;

    // The run at a point, bilinear between the four cell centres around it that lie inside the top layer, their
    // weights renormalised - astride a cliff, the run of the cell the point is in. NaN if no centre is inside.
    // Only a starting guess for ExactRunAt and the run at a ray's exit: the level march reads the cells as
    // they are.
    private double RunNear(double x, double y)
    {
        double gx = (x - _map.OriginX) / _map.Cell - 0.5, gy = (y - _map.OriginY) / _map.Cell - 0.5;
        int i0 = (int)Math.Floor(gx), j0 = (int)Math.Floor(gy);
        double fx = gx - i0, fy = gy - j0;
        double sum = 0, weight = 0, min = double.MaxValue, max = double.MinValue, nearest = double.NaN, nearestW = -1;
        for (int dj = 0; dj <= 1; dj++)
        {
            int j = j0 + dj;
            if (j < 0 || j >= _map.Ny) continue;
            double wy = dj == 0 ? 1 - fy : fy;
            for (int di = 0; di <= 1; di++)
            {
                int i = i0 + di;
                if (i < 0 || i >= _map.Nx) continue;
                int cell = _map.Cells[_map.Index(i, j)];
                if (DepthMap.LastOf(cell) != _layer) continue;
                double w = wy * (di == 0 ? 1 - fx : fx);
                double r = DepthMap.RunOf(cell);
                sum += w * r;
                weight += w;
                min = Math.Min(min, r);
                max = Math.Max(max, r);
                if (w > nearestW) { nearestW = w; nearest = r; }
            }
        }
        if (weight <= 1e-9)
            return double.NaN;
        if (max - min > JumpRuns)
        {
            // Astride a cliff an average is a depth nothing has: take the cell the point is in, or failing
            // that the nearest centre inside.
            int ix = (int)Math.Floor(gx + 0.5), iy = (int)Math.Floor(gy + 0.5);
            if (ix >= 0 && iy >= 0 && ix < _map.Nx && iy < _map.Ny && DepthMap.LastOf(_map.Cells[_map.Index(ix, iy)]) == _layer)
                return DepthMap.RunOf(_map.Cells[_map.Index(ix, iy)]);
            return nearest;
        }
        return sum / weight;
    }

    // How far below a level's run the run along the ray has to come before the level's exact entry is looked for.
    private const double BracketRuns = 1.5;

    /// <summary>
    /// The direction a ray at this angle is cast along: a millimetre-long vector rotated and rounded to whole
    /// units, as a Point64 is - a few hundredths of a degree off the angle, enough to move where a long ray
    /// grazing an edge leaves it by a tenth of a millimetre; the reference values were made with it. Also
    /// unnormalised, as the integer vector itself.
    /// </summary>
    private (double dx, double dy, double ux, double uy) RayDirection(double angle)
    {
        double unit = Math.Round(1.0 / _mmPerUnit);
        double ux = Math.Round(unit * Math.Cos(angle), MidpointRounding.AwayFromZero);
        double uy = Math.Round(unit * Math.Sin(angle), MidpointRounding.AwayFromZero);
        double length = Math.Sqrt(ux * ux + uy * uy);
        return (ux / length, uy / length, ux, uy);
    }

    // Boundaries closer together along a ray than this are one and the same.
    private const double CoincidentMm = 1e-5;

    // How close the deepest level's stretch of a ray has to come to the ray's exit to count as running out to the
    // contour. On a tilted wall the level recedes slightly with depth, so the two run together but miss by microns -
    // measured over a layer, the gaps cluster below about 5um or above about 100um with almost nothing in between,
    // and this sits in that empty band.
    private const double ReachesContourToleranceMm = 0.01;

    // How far before the exit a level found only at the exit point is entered - it touches the ray there, and
    // a level entered at the exit itself would count as never entered.
    private const double SliverMm = 1e-3;

    /// <summary>
    /// The number of consecutive layers down from the top one that hold the point, found exactly on the layers'
    /// boundaries; up to cap at most, where only whether the point holds that many matters - under a deep body the run
    /// goes on for hundreds of layers - and never past the deepest level's run, deeper than which a run decides
    /// nothing.
    ///
    /// The runs of the cells around the point - and the caller's estimate, where it has one - are guesses: each one
    /// the layers either confirm, the point held down to it and not one layer further, or that narrows where the run
    /// can lie; what is left is bisected. As the cells are trusted for a point's column, so are the layers above a
    /// boundary found. Counted one layer at a time from a single estimate instead, a start on the wrong side of a cliff
    /// beside a stem or a column - the cells either side differ by hundreds of layers - cost a layer each, about 50 per
    /// point on GMPPU.
    /// </summary>
    internal int ExactRunAt(double x, double y, double estimate = double.NaN, int cap = int.MaxValue)
    {
        if (_levelRun.Length > 0)
            cap = Math.Min(cap, _levelRun[0]);
        cap = Math.Max(cap, 1);
        if (_layerGrid == null)
        {
            if (double.IsNaN(estimate))
                estimate = RunNear(x, y);
            return double.IsNaN(estimate) ? 0 : Math.Min(cap, (int)Math.Floor(estimate + 1e-9));
        }
        // whether the layer depth layers down from the top one holds the point
        bool Holds(int depth) => _layer - depth >= 0 && _layerGrid(_layer - depth).Inside(x, y);

        // the run lies in lo..hi
        int lo = 1, hi = cap;
        Span<(double distance, int run)> guesses = stackalloc (double, int)[5];
        int count = 0;
        double gx = (x - _map.OriginX) / _map.Cell - 0.5, gy = (y - _map.OriginY) / _map.Cell - 0.5;
        int i0 = (int)Math.Floor(gx), j0 = (int)Math.Floor(gy);
        for (int dj = 0; dj <= 1; dj++)
            for (int di = 0; di <= 1; di++)
            {
                int i = i0 + di, j = j0 + dj;
                if (i < 0 || j < 0 || i >= _map.Nx || j >= _map.Ny)
                    continue;
                int cell = _map.Cells[_map.Index(i, j)];
                if (DepthMap.LastOf(cell) == _layer)
                    guesses[count++] = ((gx - i) * (gx - i) + (gy - j) * (gy - j), DepthMap.RunOf(cell));
            }
        if (!double.IsNaN(estimate))
            guesses[count++] = (-1, (int)Math.Floor(estimate + 1e-9));
        guesses[..count].Sort((p, q) => p.distance.CompareTo(q.distance));
        for (int g = 0; g < count && lo < hi; g++)
        {
            int run = Math.Clamp(guesses[g].run, 1, cap);
            if (run < lo || run > hi)
                continue;
            if (!Holds(run - 1))
                hi = run - 1;
            else if (run >= cap || !Holds(run))
                return run;
            else
                lo = run + 1;
        }
        while (lo < hi)
        {
            int mid = (lo + hi + 1) / 2;
            if (Holds(mid - 1)) lo = mid; else hi = mid - 1;
        }
        return lo;
    }

    /// <summary>The depth of a ladder level by its index, deepest first; 0 for the index past the last, none.</summary>
    public double LevelDepth(int level) => level < _levelDepth.Length ? _levelDepth[level] : 0;

    /// <summary>The deepest level of the ladder: the probe depth, or the part's bottom where it is shallower.</summary>
    public double DeepestLevelDepth => _levelDepth.Length > 0 ? _levelDepth[0] : 0;

    /// <summary>
    /// Where along a ray, from its origin to its exit, its depth in the top layer peaks: every stretch where the
    /// depth - the deepest ladder level the column under the ray reaches - stops rising and then falls before the
    /// ray exits; at the start of that stretch, with its depth. Read every stepMm off the cells. Depth still rising
    /// at the exit is no peak: the material runs out there, it does not reach down. Only a real peak counts: the
    /// depth at the origin itself is no rise, the ray has to rise into it; and a fall to no material at all is the
    /// material running out, not a shallower stretch behind a support.
    /// </summary>
    /// <param name="onMaterial">
    /// None past where the ray first leaves the material: for a ray that only looks for supports for another, the
    /// material running out beside that one is none.
    /// </param>
    internal List<(double distance, double depth)> DepthMaximaAlong(Point64 origin, double orientation, double exitMm, double stepMm,
        bool onMaterial = false)
    {
        var (dx, dy, _, _) = RayDirection(orientation);
        var maxima = new List<(double, double)>();
        double previous = -1, plateauStart = 0;
        bool rising = false;
        for (double t = 0; t <= exitMm; t += stepMm)
        {
            double depth = DepthNear(origin.X + dx * t / _mmPerUnit, origin.Y + dy * t / _mmPerUnit);
            if (onMaterial && depth <= 0 && t > 0)
                break;
            if (t > 0 && depth > previous + 1e-9)
            {
                plateauStart = EnteredAt(t - stepMm, t, depth);
                rising = true;
            }
            else if (depth < previous - 1e-9 && rising)
            {
                if (depth > 0)
                    maxima.Add((plateauStart, previous));
                rising = false;
            }
            previous = depth;
        }
        return maxima;

        // Where between two samples the ray first reaches a depth, cell by cell of the depth map: a support's face, not
        // the first sample past it. A maximum read a step into the support put the switch point - the cantilever's new
        // anchor - up to a step past the face, outside the cliff window before it, and the cantilever took the support's
        // own depth for its section there: along a wedge's edge between two fins, 0.12mm of skin and then a fin, one
        // direction came out 300 times as stiff as its mirror.
        double EnteredAt(double from, double to, double depth)
        {
            double cell = _map.Cell * _mmPerUnit;
            for (double u = from + cell; u < to; u += cell)
                if (DepthNear(origin.X + dx * u / _mmPerUnit, origin.Y + dy * u / _mmPerUnit) >= depth - 1e-9)
                    return u;
            return to;
        }
    }

    // The depth of the column at a point of the top layer: the deepest ladder level its run reaches, 0 off material.
    private double DepthNear(double x, double y)
    {
        double run = RunNear(x, y);
        if (!double.IsNaN(run))
            for (int l = 0; l < _levelRun.Length; l++)
                if (_levelRun[l] <= run + 1e-9)
                    return _levelDepth[l];
        return 0;
    }

    /// <summary>The depth of the column under a ray at a distance along it - see DepthMaximaAlong.</summary>
    internal double DepthAlong(Point64 origin, double orientation, double distanceMm)
    {
        var (dx, dy, _, _) = RayDirection(orientation);
        return DepthNear(origin.X + dx * distanceMm / _mmPerUnit, origin.Y + dy * distanceMm / _mmPerUnit);
    }

    /// <summary>The depth of the column at a point of the top layer, in mm - see DepthMaximaAlong.</summary>
    internal double DepthAt(double xMm, double yMm) => DepthNear(xMm / _mmPerUnit, yMm / _mmPerUnit);

    /// <summary>
    /// Where the candidate rays of a ray's sector cross a support: the distances of their depth maxima - see
    /// DepthMaximaAlong - out to endMm, for the ray itself to evaluate as its own switch candidates. The sector is the
    /// ray's share of a fan of rayCount: eachSide candidate rays on either side of it split the sector into 2 eachSide + 1
    /// equal parts, the ray in the middle one - symmetric about the ray, and as far from the next sector's as from
    /// each other - see StabilityAnalysisSettings.SwitchCandidateRaysEachSide. Only the depth is read along them,
    /// nothing is built.
    /// </summary>
    internal List<double> SectorSupportDistances(Point64 origin, double orientation, double endMm, double stepMm, int rayCount, int eachSide)
    {
        var distances = new List<double>();
        double step = 2 * Math.PI / rayCount / (2 * eachSide + 1);
        for (int j = 1; j <= eachSide; j++)
            foreach (int side in new[] { -1, 1 })
                foreach (var (at, _) in DepthMaximaAlong(origin, orientation + side * j * step, endMm, stepMm, onMaterial: true))
                    distances.Add(at);
        return distances;
    }

    /// <summary>Whether a region of this layer, by its LayerRegion.Index, is joined to the build plate - see DepthMap.RegionReachesPlate.</summary>
    public bool RegionReachesPlate(int regionIndex) => _map.RegionReachesPlate(regionIndex);

    [ThreadStatic] private static List<double>? t_kt, t_kr;

    /// <summary>
    /// Along one ray, from its origin to its exit: where it first enters each ladder level, deepest first -
    /// written into entry, +infinity where never - the deepest level it enters, and whether that level runs out
    /// to the contour.
    /// </summary>
    /// <remarks>
    /// A level is the region held by every layer from its birth layer up. The run - the layers held
    /// consecutively down from the top one - is read off the cells along the ray, each cell's from where the
    /// ray enters it. That run only brackets where a level begins: once a cell has come within BracketRuns of
    /// the level's run, the ray is followed on from the cell before it to where it enters the level's birth
    /// layer, exactly, on that layer's boundary. A cell only says what lies under its centre, so the bracket
    /// is kept a cell early; where there is no boundary to follow, the run itself decides.
    /// </remarks>
    private (int deepest, bool reachesContour) MarchLevels(double px, double py, double dx, double dy, double lengthUnits,
        double exitMm, double[] entry, int originRun)
    {
        int levels = _levelRun.Length;

        // The run sampled along the ray: kt the distances (mm), kr the runs there. Kept per thread.
        var kt = t_kt ??= new List<double>(256);
        var kr = t_kr ??= new List<double>(256);
        kt.Clear();
        kr.Clear();
        kt.Add(0);
        kr.Add(originRun);
        {
            // An Amanatides-Woo walk over the cells, inline: this is the innermost loop of the whole analysis.
            double cell = _map.Cell;
            double fx = (px - _map.OriginX) / cell, fy = (py - _map.OriginY) / cell;
            int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
            int stepX = dx > 0 ? 1 : -1, stepY = dy > 0 ? 1 : -1;
            double tMaxX = dx != 0 ? ((ix + (dx > 0 ? 1 : 0)) - fx) * cell / dx : double.PositiveInfinity;
            double tMaxY = dy != 0 ? ((iy + (dy > 0 ? 1 : 0)) - fy) * cell / dy : double.PositiveInfinity;
            double tDeltaX = dx != 0 ? cell / Math.Abs(dx) : double.PositiveInfinity;
            double tDeltaY = dy != 0 ? cell / Math.Abs(dy) : double.PositiveInfinity;
            int deepestRun = _levelRun[0];
            int nx = _map.Nx, ny = _map.Ny;
            int[] cells = _map.Cells;
            int key = DepthMap.LastKey(_layer);
            // The origin's cell is left out: the origin's own run is known exactly.
            double tEnter;
            if (tMaxX < tMaxY) { ix += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
            else { iy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
            while (tEnter < lengthUnits)
            {
                if (ix >= 0 && iy >= 0 && ix < nx && iy < ny)
                {
                    int held = cells[_map.Index(ix, iy)];
                    if (held >> DepthMap.LastShift == key)
                    {
                        int run = held & DepthMap.RunMask;
                        kt.Add(tEnter * _mmPerUnit);
                        kr.Add(run);
                        // Every level is bracketed once the deepest one's run is reached; what lies beyond
                        // is only followed on the layers' own boundaries.
                        if (run >= deepestRun)
                            break;
                    }
                }
                if (tMaxX < tMaxY) { ix += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
                else { iy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
            }
        }
        double runAtExit = RunNear(px + dx * (lengthUnits - 1), py + dy * (lengthUnits - 1));
        if (double.IsNaN(runAtExit))
            runAtExit = kr[^1];
        kt.Add(exitMm);
        kr.Add(runAtExit);

        int deepest = levels;
        while (deepest > 0 && _levelRun[deepest - 1] <= originRun)
            entry[--deepest] = 0;

        // The first point along the ray where the run reaches a value - or, for a bracket, the last sample
        // before it, which the level cannot have begun ahead of whatever lies between the samples. The values
        // asked for only grow, so each search picks up at the sample the last one stopped at.
        int bracketAt = 1, reachAt = 1;
        double Reach(double value, bool bracket, ref int i)
        {
            if (kr[0] >= value) return 0;
            while (i < kt.Count && kr[i] < value)
                i++;
            if (i >= kt.Count) return double.PositiveInfinity;
            double t0 = kt[i - 1], r0 = kr[i - 1], t1 = kt[i], r1 = kr[i];
            return bracket || r1 <= r0 ? t0 : t0 + (value - r0) / (r1 - r0) * (t1 - t0);
        }
        // The higher of the two samples either side of a point: across a cliff the interpolated run is no guide.
        double RunAround(double t)
        {
            int i = kt.BinarySearch(t);
            if (i >= 0) return kr[i];
            i = ~i;
            if (i <= 0) return kr[0];
            if (i >= kt.Count) return kr[^1];
            return Math.Max(kr[i - 1], kr[i]);
        }

        while (deepest > 0)
        {
            int k = deepest - 1;
            double need = _levelRun[k];
            double bracket = Reach(need - BracketRuns, true, ref bracketAt);
            if (double.IsPositiveInfinity(bracket))
                break;

            double e = Reach(need, false, ref reachAt);
            if (_layerGrid != null)
            {
                // From the bracket, not from where the level above began: on a cliff every layer shares that
                // boundary, and the ray would start on it.
                double from = bracket;

                // The level begins where the last of its layers to take the ray in does. Usually that is its
                // birth layer, the deepest, which recedes furthest; but where a column narrows and widens again
                // below the top layer - above a closed cavity's floor, at a waist or a groove - one in between
                // does, and it is the first one down from the top the cells say is missing at the bracket.
                double runAtBracket = kr[0] >= need - BracketRuns ? kr[0] : kr[bracketAt - 1];
                int missing = _layer - (int)Math.Floor(runAtBracket + 1e-9);
                int candidates = missing > _levelBirth[k] && missing < _layer ? 2 : 1;

                // The first point from the bracket on that every candidate holds: each in turn either holds the
                // ray where the search stands - its next crossing is a way out - or moves the search on to where
                // it takes the ray in, after which the others are asked again. The bracket's run is that of a
                // cell centre, so the search can start inside a layer the cells call missing; a first entry
                // taken from there is where the layer takes the ray in again behind a gap further on, which put
                // whole tapers on the far side of a groove.
                double latest = from;
                bool never = false;
                for (int c = 0, holding = 0, steps = 0; holding < candidates && steps < 4 * candidates; c = (c + 1) % candidates, steps++)
                {
                    var grid = _layerGrid(c == 0 ? _levelBirth[k] : missing);
                    double sx = px + dx * latest / _mmPerUnit, sy = py + dy * latest / _mmPerUnit;
                    double next = grid.NextCrossing(sx, sy, dx, dy, lengthUnits - latest / _mmPerUnit, out bool entering);
                    // No crossing on the way out: never, unless the ray is inside the layer already. Looked up
                    // even at the origin: the origin's run only says some layer of the level is missing there,
                    // not which. With nothing crossed, the rest of the ray is all inside or all outside, so it
                    // is looked up half way along it - the search may stand right on a boundary the layers
                    // share, a stem's edge under a finger, where inside or not is a matter of rounding.
                    if (double.IsPositiveInfinity(next))
                    {
                        double half = 0.5 * (lengthUnits - latest / _mmPerUnit);
                        if (!grid.Inside(sx + dx * half, sy + dy * half)) { never = true; break; }
                        holding++;
                    }
                    else if (entering)
                    {
                        latest += next * _mmPerUnit;
                        holding = 1;
                    }
                    else
                        holding++;
                }
                if (never)
                    break;
                if (latest == from)
                    e = Math.Min(e, from);          // inside all of them where the search began
                else if (RunAround(latest) >= need - 1 - BracketRuns)
                    e = latest;                     // only where the layers in between hold the ray as well
            }
            // A level that only begins at the exit, where its boundary meets the top layer's, is never entered -
            // one that begins a micron before it is.
            if (double.IsPositiveInfinity(e) || e >= exitMm - CoincidentMm)
                break;
            entry[k] = deepest < levels ? Math.Max(e, entry[deepest]) : e;
            deepest = k;
        }

        if (deepest >= levels)
            return (deepest, false);
        if (_layerGrid == null)
            return (deepest, runAtExit >= _levelRun[deepest]);

        // Whether the deepest level runs out to the contour: its stretch of the ray may end up to
        // ReachesContourToleranceMm short of the exit, so look just inside that - on the
        // level's birth layer, the cells vouching for the layers above it. Counting the layers held there exactly
        // settles a few more borderline rays, where a level's boundary passes within hundredths of a millimetre
        // of the exit - but it asks for whatever layers the run there happens to end at, edge grids built for
        // nothing else, and on a large part that doubled the whole analysis for a few points in a thousand.
        double reachT = Math.Max(exitMm - 0.9 * ReachesContourToleranceMm, 0);
        double qx = px + dx * reachT / _mmPerUnit, qy = py + dy * reachT / _mmPerUnit;
        bool reaches = entry[deepest] >= reachT
                       || (RunAround(reachT) >= _levelRun[deepest] - 1 - BracketRuns && _layerGrid(_levelBirth[deepest]).Inside(qx, qy));

        // Deeper levels may touch the ray in a sliver at the exit that no cell centre lies in. Count the layers
        // under the exit point itself, going on down from the deepest level entered, and let the extra levels
        // in just before the exit.
        if (reaches && deepest > 0)
        {
            double ex = px + dx * (lengthUnits - 1), ey = py + dy * (lengthUnits - 1);
            int lowestHolding = _levelBirth[deepest];
            for (int j = _levelBirth[deepest] - 1; j >= _levelBirth[0]; j--)
            {
                if (!_layerGrid(j).Inside(ex, ey))
                    break;
                lowestHolding = j;
            }
            int exact = deepest;
            while (exact > 0 && _levelBirth[exact - 1] >= lowestHolding)
                exact--;
            for (int k = deepest - 1; k >= exact; k--)
                entry[k] = Math.Max(entry[k + 1], exitMm - SliverMm);
            deepest = exact;
        }
        return (deepest, reaches);
    }

    /// <summary>
    /// Casts every analysis point's fan of rays: every ray's top-layer exit, the deepest ladder level
    /// it enters before it, where it enters that level, and whether that level reaches the exit - plus, kept on
    /// the ray for what follows, where it enters every other level.
    /// </summary>
    public List<PointRays> CastRays(List<Point64> analysisPoints, LayerRegion region, int rayCount)
    {
        var edgeGrid = EdgeGridOf(region);
        double maxUnits = RayBoundMm / _mmPerUnit;
        int levels = _levelDepth.Length;
        var results = new List<PointRays>(analysisPoints.Count);

        foreach (var origin in analysisPoints)
        {
            int originRun = ExactRunAt(origin.X, origin.Y);
            bool originInside = edgeGrid.Inside(origin.X, origin.Y);
            var rays = new List<Ray>(rayCount);
            for (int r = 0; r < rayCount; r++)
            {
                double angle = r * Math.PI * 2 / rayCount;
                var (dx, dy, _, _) = RayDirection(angle);
                double exitUnits = originInside ? edgeGrid.FirstCrossing(origin.X, origin.Y, dx, dy, maxUnits) : 0;

                double exitMm = exitUnits * _mmPerUnit;
                var entry = new double[levels];
                Array.Fill(entry, double.PositiveInfinity);
                int deepest = levels;       // index of the deepest level entered so far; levels = none
                bool reaches = false;
                if (exitUnits > 0)
                    (deepest, reaches) = MarchLevels(origin.X, origin.Y, dx, dy, exitUnits, exitMm, entry, originRun);

                Ray rep;
                if (deepest < levels && entry[deepest] < exitMm - 1e-9)
                    rep = new Ray(angle, exitMm, _levelDepth[deepest], entry[deepest],
                        _levelDepth[deepest] > 0 && reaches);
                else
                    rep = new Ray(angle, exitMm, 0, 0);
                if (rep.MaxDepth <= 0)
                    rep.MaxDepthReachesExit = false;
                rep.LevelEntry = entry;
                rays.Add(rep);
            }

            double stableDepth = rays.Count == 0 ? 1 : rays.Max(c => c.MaxDepth);
            results.Add(new PointRays(rays, origin, stableDepth));
        }

        return results;
    }

    /// <summary>Where a ray from origin at angle leaves the top layer, mm, as CastRays finds it; 0 from outside it.</summary>
    public double ExitAlong(Point64 origin, double angle, LayerRegion region)
    {
        var edgeGrid = EdgeGridOf(region);
        if (!edgeGrid.Inside(origin.X, origin.Y))
            return 0;
        var (dx, dy, _, _) = RayDirection(angle);
        return edgeGrid.FirstCrossing(origin.X, origin.Y, dx, dy, RayBoundMm / _mmPerUnit) * _mmPerUnit;
    }

    // How finely a level's fall or return along a ray is placed, by bisection on the layers' own boundaries: one
    // unit of the coordinates.
    private const double DepthStepMm = 1e-3;

    [ThreadStatic] private static List<double>? t_ft, t_fr;

    /// <summary>
    /// Where the depth under the given rays - the spider's - falls back before their anchors: over a support or a
    /// rib under a cantilever, the material deepens and thins again behind it. Fills Ray.DepthSteps and
    /// Ray.LevelFinalEntry for every ray it does so on and resolves its ramp end again on the final entries - see
    /// ResolveRampEndDepths. The first entries alone say a level holds from where it is first entered on, which
    /// carried a bump's depth all the way to the anchor and put the ramp end into it. A ray that only deepens - nearly
    /// all of them - is left as it was. The rays in skip are left alone: switched rays, whose anchor the switch set.
    ///
    /// The cells along the ray say how deep it is. Where one is clearly shallower than the first entries say -
    /// BracketRuns below the level's run, more than a cell's centre off the ray can make it - and the layers
    /// themselves agree, the depth falls. From there on the ray is followed cell by cell, the layers asked only where
    /// a cell disagrees with the level found so far, and every change of level placed on the layers by bisection,
    /// to DepthStepMm - a cliff's levels all at once where they change together. Only the spider's rays: on GMPPU,
    /// done for every ray cast, it made the whole analysis 13 times slower.
    /// </summary>
    public void FindDepthFalls(List<PointRays> results, ISet<Ray> skip)
    {
        if (_layerGrid == null)
            return;
        foreach (var result in results)
            foreach (var ray in result.Rays)
            {
                if (ray.LevelEntry == null || ray.MaxDepth <= 0 || skip.Contains(ray))
                    continue;
                int deepest = Array.FindIndex(ray.LevelEntry, e => !double.IsPositiveInfinity(e));
                if (deepest < 0 || !FindDepthFalls(ray, result.AnalysisPoint, deepest))
                    continue;
                ray.RampEndDepth = ray.MaxDepth;
                ray.RampNextDepth = double.PositiveInfinity;
                ResolveRampEnd(ray);
            }
    }

    // One ray: whether its depth falls back before its anchor, and if so its steps and final entries.
    private bool FindDepthFalls(Ray ray, Point64 origin, int deepest)
    {
        var entry = ray.LevelEntry!;
        int levels = _levelRun.Length;
        double anchor = entry[deepest];
        var (dx, dy, _, _) = RayDirection(ray.Orientation);
        double px = origin.X, py = origin.Y;

        // the cells' runs along the ray out to the anchor, the anchor itself last
        var kt = t_ft ??= new List<double>(256);
        var kr = t_fr ??= new List<double>(256);
        SampleRuns(px, py, dx, dy, anchor, kt, kr);
        if (kt.Count < 2)
            return false;

        int LevelOf(double run)
        {
            int k = levels;
            while (k > 0 && _levelRun[k - 1] <= run + 1e-9)
                k--;
            return k;
        }
        int ExactLevel(double t, double estimate = double.NaN) =>
            LevelOf(ExactRunAt(px + dx * t / _mmPerUnit, py + dy * t / _mmPerUnit, estimate));
        // the level the first entries put at t: the deepest entered by then
        int Expected(double t)
        {
            int k = levels;
            while (k > deepest && entry[k - 1] <= t)
                k--;
            return k;
        }
        double Middle(int i) => 0.5 * (kt[i] + kt[i + 1]);

        int first = -1;
        for (int i = 0; i < kt.Count - 1 && first < 0; i++)
        {
            int expected = Expected(kt[i]);
            if (expected < levels && kr[i] < _levelRun[expected] - BracketRuns && ExactLevel(Middle(i), kr[i]) > expected)
                first = i;
        }
        if (first < 0)
            return false;

        // Where the level under the ray changes from one to another between a and b - the level at a, the level at
        // b: for every level crossed, where it is crossed; at one distance where they all change together.
        var steps = new List<(double Distance, int Level)>();
        void Cross(double a, int from, double b, int to)
        {
            bool rises = to < from;
            // whether t is past level k: holds it, for a rise; no longer holds it, for a fall
            bool Past(double t, int k) =>
                ExactRunAt(px + dx * t / _mmPerUnit, py + dy * t / _mmPerUnit, double.NaN, _levelRun[k]) >= _levelRun[k] == rises;
            // where the level reaches k - for a rise - or leaves it - for a fall: the first point past k. Usually where
            // the ray enters or leaves the level's deepest layer - as for a first entry, one crossing found on that
            // layer and checked just beyond it; where a layer in between decides, by bisection. Bisecting every level
            // made GMPPU, its long rays over slowly changing depths, 20 times slower.
            double At(int k)
            {
                // a level the ray has not held before is entered where it is first entered, exactly
                if (rises && entry[k] >= a && entry[k] <= b)
                    return entry[k];
                var edges = _layerGrid!(_levelBirth[k]);
                double t = a;
                for (int n = 0; n < 4; n++)
                {
                    double next = edges.NextCrossing(px + dx * t / _mmPerUnit, py + dy * t / _mmPerUnit, dx, dy, (b - t) / _mmPerUnit, out bool entering);
                    if (double.IsPositiveInfinity(next))
                        break;
                    t += next * _mmPerUnit;
                    if (entering == rises)
                    {
                        if (Past(Math.Min(t + DepthStepMm, b), k))
                            return t;
                        break;
                    }
                }
                double lo = a, hi = b;
                while (hi - lo > DepthStepMm)
                {
                    double m = 0.5 * (lo + hi);
                    if (Past(m, k)) hi = m; else lo = m;
                }
                return hi;
            }
            int firstCrossed = rises ? from - 1 : from, lastCrossed = rises ? to : to - 1;
            double start = At(firstCrossed), end = firstCrossed == lastCrossed ? start : At(lastCrossed);
            if (end - start <= DepthStepMm)
            {
                steps.Add((end, to));
                return;
            }
            int step = rises ? -1 : 1;
            for (int k = firstCrossed; k != lastCrossed + step; k += step)
                steps.Add((k == firstCrossed ? start : k == lastCrossed ? end : At(k), rises ? k : k + 1));
        }

        // Up to the cell before the first fall the first entries hold, exactly.
        double known = first > 0 ? Middle(first - 1) : 0;
        for (int k = levels - 1; k >= deepest; k--)
            if (entry[k] > 0 && entry[k] <= known && (steps.Count == 0 || entry[k] > steps[^1].Distance))
                steps.Add((entry[k], k));
            else if (entry[k] > 0 && entry[k] <= known)
                steps[^1] = (steps[^1].Distance, k);
        int current = Expected(known);

        // From there on cell by cell, the layers asked where a cell disagrees - two cells in a row: one alone is the cells'
        // own noise. Rising into levels the ray has not held before, their first entries say where, exactly.
        for (int i = first; i < kt.Count - 1; i++)
        {
            int cellLevel = LevelOf(kr[i]);
            if (cellLevel == current || (i > first && i + 1 < kt.Count - 1 && LevelOf(kr[i + 1]) == current))
                continue;
            double t = Middle(i);
            if (cellLevel < current && entry[current - 1] >= known && entry[current - 1] <= t)
            {
                while (current > deepest && entry[current - 1] >= known && entry[current - 1] <= t)
                {
                    current--;
                    if (steps.Count > 0 && entry[current] - steps[^1].Distance <= DepthStepMm)
                        steps[^1] = (steps[^1].Distance, current);
                    else
                        steps.Add((entry[current], current));
                }
                known = t;
                continue;
            }
            int level = ExactLevel(t, kr[i]);
            if (level != current)
            {
                Cross(known, current, t, level);
                current = level;
            }
            known = t;
        }
        // the levels are nested: every one holds at the anchor
        if (current != deepest)
            Cross(known, current, anchor, deepest);

        var final = (double[])entry.Clone();
        for (int j = 0; j < steps.Count; j++)
            for (int k = steps[j].Level; k < (j > 0 ? steps[j - 1].Level : levels); k++)
                final[k] = steps[j].Distance;
        ray.LevelFinalEntry = final;
        ray.DepthSteps = steps.ToArray();
        return true;
    }

    // The runs of the top layer's cells along a ray from its origin, each from where the ray enters the cell, out to
    // untilMm - which closes the list. The origin's own cell is left out, as the level march leaves it out.
    private void SampleRuns(double px, double py, double dx, double dy, double untilMm, List<double> kt, List<double> kr)
    {
        kt.Clear();
        kr.Clear();
        double cell = _map.Cell, until = untilMm / _mmPerUnit;
        double fx = (px - _map.OriginX) / cell, fy = (py - _map.OriginY) / cell;
        int ix = (int)Math.Floor(fx), iy = (int)Math.Floor(fy);
        int stepX = dx > 0 ? 1 : -1, stepY = dy > 0 ? 1 : -1;
        double tMaxX = dx != 0 ? ((ix + (dx > 0 ? 1 : 0)) - fx) * cell / dx : double.PositiveInfinity;
        double tMaxY = dy != 0 ? ((iy + (dy > 0 ? 1 : 0)) - fy) * cell / dy : double.PositiveInfinity;
        double tDeltaX = dx != 0 ? cell / Math.Abs(dx) : double.PositiveInfinity;
        double tDeltaY = dy != 0 ? cell / Math.Abs(dy) : double.PositiveInfinity;
        int key = DepthMap.LastKey(_layer);
        double tEnter;
        if (tMaxX < tMaxY) { ix += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
        else { iy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
        while (tEnter < until)
        {
            if (ix >= 0 && iy >= 0 && ix < _map.Nx && iy < _map.Ny)
            {
                int held = _map.Cells[_map.Index(ix, iy)];
                if (held >> DepthMap.LastShift == key)
                {
                    kt.Add(tEnter * _mmPerUnit);
                    kr.Add(held & DepthMap.RunMask);
                }
            }
            if (tMaxX < tMaxY) { ix += stepX; tEnter = tMaxX; tMaxX += tDeltaX; }
            else { iy += stepY; tEnter = tMaxY; tMaxY += tDeltaY; }
        }
        kt.Add(untilMm);
        kr.Add(double.NaN);
    }

    // ------------------------------------------------------------------------------------------------------
    // Walking down the raw slices
    // ------------------------------------------------------------------------------------------------------

    /// <summary>
    /// A ray's cells with each cell's most recent run of layers, walked only as far out as the slices asked about
    /// need: a ray is cast to the full length allowed, but the stretch that matters usually ends a few
    /// millimetres out. Neighbouring cells with the same run are held as one stretch.
    /// </summary>
    private sealed class RayColumn
    {
        private DepthMap _map = null!;
        private double _mmPerUnit, _length, _tDeltaX, _tDeltaY;
        private int _stepX, _stepY;
        private int _ix, _iy;
        private double _tMaxX, _tMaxY, _tEnter;

        private double[] _enter = new double[64], _leave = new double[64];
        private int[] _first = new int[64], _last = new int[64];
        private bool[] _earlier = new bool[64];
        private int _count;

        // Every stretch before _clear holds nothing from _clearLayer down: its run of layers starts above it.
        private int _clear, _clearLayer = int.MaxValue;

        // Starts the column afresh for another ray, keeping the storage: a walk takes millions of rays.
        public void Reset(DepthMap map, double mmPerUnit, double px, double py, double dx, double dy, double lengthUnits)
        {
            _count = 0;
            _clear = 0;
            _clearLayer = int.MaxValue;
            _tEnter = 0;
            _map = map;
            _mmPerUnit = mmPerUnit;
            _length = lengthUnits;
            double cell = map.Cell;
            double fx = (px - map.OriginX) / cell, fy = (py - map.OriginY) / cell;
            _ix = (int)Math.Floor(fx);
            _iy = (int)Math.Floor(fy);
            _stepX = dx > 0 ? 1 : -1;
            _stepY = dy > 0 ? 1 : -1;
            _tMaxX = dx != 0 ? ((_ix + (dx > 0 ? 1 : 0)) - fx) * cell / dx : double.PositiveInfinity;
            _tMaxY = dy != 0 ? ((_iy + (dy > 0 ? 1 : 0)) - fy) * cell / dy : double.PositiveInfinity;
            _tDeltaX = dx != 0 ? cell / Math.Abs(dx) : double.PositiveInfinity;
            _tDeltaY = dy != 0 ? cell / Math.Abs(dy) : double.PositiveInfinity;
        }

        private bool Done => _tEnter >= _length;

        // Walks on by up to this many cells, one Amanatides-Woo step at a time.
        private void Extend(int cells)
        {
            for (int n = 0; n < cells && _tEnter < _length; n++)
            {
                double tLeave = Math.Min(Math.Min(_tMaxX, _tMaxY), _length);
                int first = int.MaxValue, last = int.MinValue;
                bool earlier = false;
                if (_ix >= 0 && _iy >= 0 && _ix < _map.Nx && _iy < _map.Ny)
                {
                    int held = _map.Cells[_map.Index(_ix, _iy)];
                    if (held != 0)
                    {
                        last = DepthMap.LastOf(held);
                        first = last - DepthMap.RunOf(held) + 1;
                        earlier = DepthMap.HadEarlier(held);
                    }
                }
                if (_count > 0 && _first[_count - 1] == first && _last[_count - 1] == last && _earlier[_count - 1] == earlier)
                    _leave[_count - 1] = tLeave * _mmPerUnit;
                else
                {
                    if (_count == _enter.Length)
                    {
                        Array.Resize(ref _enter, _count * 2);
                        Array.Resize(ref _leave, _count * 2);
                        Array.Resize(ref _first, _count * 2);
                        Array.Resize(ref _last, _count * 2);
                        Array.Resize(ref _earlier, _count * 2);
                    }
                    _enter[_count] = _tEnter * _mmPerUnit;
                    _leave[_count] = tLeave * _mmPerUnit;
                    _first[_count] = first;
                    _last[_count] = last;
                    _earlier[_count] = earlier;
                    _count++;
                }
                if (_tMaxX < _tMaxY) { _ix += _stepX; _tEnter = _tMaxX; _tMaxX += _tDeltaX; }
                else { _iy += _stepY; _tEnter = _tMaxY; _tMaxY += _tDeltaY; }
            }
        }

        // Whether stretch k exists, walking on for it if need be - a few cells at a time, as the stretch looked
        // for is usually close.
        private bool Has(int k)
        {
            while (k >= _count && !Done)
                Extend(32);
            return k < _count;
        }

        private bool Holds(int k, int j) => _first[k] <= j && j <= _last[k];

        /// <summary>
        /// Where the first stretch the slice of layer j holds begins, if it begins no later than limit (mm). Walking
        /// down the slices one at a time, the stretches in front of a tilted wall hold none of them; they are
        /// passed over once rather than for every slice. With orMaybe, a stretch that had material before its
        /// current run - under a closed cavity, say - counts as well for a slice below that run: what it held
        /// there is not known.
        /// </summary>
        public bool FirstHeld(int j, double limit, out double firstEntry, bool orMaybe = false)
        {
            firstEntry = 0;
            if (j > _clearLayer)
                _clear = 0;
            _clearLayer = j;
            for (int k = _clear; Has(k) && _enter[k] <= limit; k++)
            {
                bool maybe = orMaybe && _earlier[k] && j < _first[k];
                if (Holds(k, j) || maybe)
                {
                    firstEntry = _enter[k];
                    return true;
                }
                if (k == _clear && _first[k] > j && !_earlier[k])
                    _clear++;
            }
            return false;
        }

        /// <summary>
        /// GridRayCaster.ExactConnectedEntry on the cells: position itself where a stretch of layer j holds it, else
        /// where the next one ahead begins, no later than limit. NaN if neither.
        /// </summary>
        public double ConnectedEntry(int j, double position, double limit)
        {
            for (int k = 0; Has(k) && _enter[k] <= limit; k++)
            {
                if (!Holds(k, j) || _leave[k] < position)
                    continue;
                return _enter[k] > position ? _enter[k] : position;
            }
            return double.NaN;
        }

        /// <summary>
        /// Of the stretches along the ray that the raw slice of layer j holds and that begin no later than limit
        /// (mm): whether there are any, where the last of them ends, and - when asked for - where the first
        /// begins. The last is found looking back from the limit.
        /// </summary>
        public bool Span(int j, double limit, bool wantFirst, out double firstEntry, out double lastExit)
        {
            firstEntry = lastExit = 0;
            // Walked out to past the limit - by distance walked: the last stretch may be a long merged one.
            while (!Done && _tEnter * _mmPerUnit <= limit)
                Extend(256);
            int k = Array.BinarySearch(_enter, 0, _count, limit);
            k = k >= 0 ? k : ~k - 1;        // the last stretch beginning no later than the limit
            while (k >= 0 && !Holds(k, j))
                k--;
            if (k < 0)
                return false;
            int end = k;
            while (Has(end + 1) && Holds(end + 1, j))
                end++;
            lastExit = _leave[end];
            if (wantFirst)
                FirstHeld(j, limit, out firstEntry);
            return true;
        }
    }

    // One column per thread, reset for every ray: a walk and a descent each hold one column at a time.
    [ThreadStatic] private static RayColumn? t_column;

    private RayColumn Column(Point64 origin, double orientation, double lengthMm)
    {
        var (dx, dy, _, _) = RayDirection(orientation);
        var column = t_column ??= new RayColumn();
        column.Reset(_map, _mmPerUnit, origin.X, origin.Y, dx, dy, lengthMm / _mmPerUnit);
        return column;
    }

    private int SliceIndexNearestDepth(double depth)
    {
        int best = 0;
        double bestDelta = Math.Abs(_sliceDepth[0] - depth);
        for (int i = 1; i < _sliceDepth.Length; i++)
        {
            double delta = Math.Abs(_sliceDepth[i] - depth);
            if (delta < bestDelta) { bestDelta = delta; best = i; }
        }
        return best;
    }

    // Indices of the slices to probe, shallowest first, spaced at least the given distance apart; the deepest
    // slice whatever the spacing, every slice for a non-positive distance.
    private int[] SliceVisitOrder(double minSpacingMm)
    {
        var order = new List<int>();
        double lastDepth = double.NegativeInfinity;
        for (int s = _sliceDepth.Length - 1; s >= 0; s--)
        {
            if (s == 0 || minSpacingMm <= 0 || _sliceDepth[s] - lastDepth >= minSpacingMm - 1e-9)
            {
                lastDepth = _sliceDepth[s];
                order.Add(s);
            }
        }
        return order.ToArray();
    }

    // ------------------------------------------------------------------------------------------------------
    // Each step down, on the slice's own boundary
    // ------------------------------------------------------------------------------------------------------
    //
    // A cell only says whether its centre lies in a slice, and where a slice's boundary runs at a shallow angle
    // to the ray - a ray walking down a tilted wall almost along it - that puts its crossing several cells off.
    // Whether the next slice down still touches the stretch reached so far, and how far it carries on, decides
    // where the walk stops, and one slice more or less there moves the lever's end by millimetres. So each step
    // is taken on the slice's boundary itself, within RayGeometry.SliceContactToleranceMm; the cells only
    // point to where the slice first begins along the ray.

    /// <summary>
    /// Of the stretches along the ray that the slice holds and that begin no later than limit (mm): whether
    /// there are any, and where the last of them ends. Looked at from the limit: inside the slice there, that
    /// stretch runs on to the next boundary ahead; outside it, the last one ended at the nearest boundary behind.
    /// </summary>
    private bool ExactReach(EdgeGrid slice, Point64 origin, double dx, double dy, double limitMm, double lengthMm, out double reachMm)
    {
        reachMm = 0;
        double p = limitMm / _mmPerUnit, px = origin.X + dx * p, py = origin.Y + dy * p;
        double ahead = slice.NextCrossing(px, py, dx, dy, lengthMm / _mmPerUnit - p, out bool entering);
        if (!double.IsPositiveInfinity(ahead) && !entering)
        {
            reachMm = limitMm + ahead * _mmPerUnit;
            return true;
        }
        double behind = slice.NextCrossing(px, py, -dx, -dy, p, out bool enteringBackwards);
        if (double.IsPositiveInfinity(behind))
        {
            // No boundary between the origin and the limit: the slice holds all of it, or none. Rare enough to
            // look up.
            if (!slice.Inside(px, py))
                return false;
            reachMm = lengthMm;
            return true;
        }
        if (!enteringBackwards)
        {
            // Inside at the limit with no boundary ahead: the stretch runs out to the end of the ray.
            reachMm = lengthMm;
            return true;
        }
        reachMm = limitMm - behind * _mmPerUnit;
        return true;
    }

    /// <summary>
    /// Where the walk goes on in this slice, at positionMm along the ray so far: there still, where the slice holds
    /// that position - the wall dropping straight down, whatever joins it from the side; where it does not, where
    /// the slice's material begins further along, up to limitMm - the wall leaning out; still there as well where
    /// the material behind reaches the position within the contact tolerance. NaN where none of these: the wall has
    /// turned back towards the free edge, and the walk ends. Looked at a little past the position, so a wall
    /// dropping straight down holds it.
    /// </summary>
    private double ExactConnectedEntry(EdgeGrid slice, Point64 origin, double dx, double dy, double positionMm, double limitMm, double lengthMm)
    {
        double q = positionMm + WalkProbeMm, qu = q / _mmPerUnit, qx = origin.X + dx * qu, qy = origin.Y + dy * qu;
        double ahead = slice.NextCrossing(qx, qy, dx, dy, lengthMm / _mmPerUnit - qu, out bool entering);
        bool inside = double.IsPositiveInfinity(ahead) ? slice.Inside(qx, qy) : !entering;
        if (inside)
            return positionMm;
        if (!double.IsPositiveInfinity(ahead) && q + ahead * _mmPerUnit <= limitMm)
            return q + ahead * _mmPerUnit;
        double back = slice.NextCrossing(qx, qy, -dx, -dy, qu, out _);
        return !double.IsPositiveInfinity(back) && q - back * _mmPerUnit >= positionMm - RayGeometry.SliceContactToleranceMm
            ? positionMm : double.NaN;
    }

    // How far past the walk's position the slice is looked at: well inside the contact tolerance.
    private const double WalkProbeMm = RayGeometry.SliceContactToleranceMm / 2;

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
    /// overlapping material, and note where along the ray the material at each depth begins. That entry
    /// distance is the lever to a pivot at that depth. How deep the walk got is the ray's ReachedDepth, which
    /// picks the spider; where along the ray it reached each depth is its WalkProfile.
    ///
    /// Only material touching the stretch the walk stands on carries it on: a separate piece further back along the
    /// ray - another plate under the point, with powder between - is not where the wall goes. Where the slice holds
    /// the walk's position the wall drops straight down there, whatever joins it from the side - a lower finger
    /// growing out of the stem the walk is going down; where it does not, the wall leans out to where the slice's
    /// material begins further along. The walk is unidirectional: it ends where neither holds, the wall having turned
    /// back towards the free edge - a bend; an anchor path completes it from there. The contour bound does not stop
    /// the walk: where the ray, from the analysis point, leaves the convex hull of the point's contour - see
    /// RayGeometry.HullExitAlong. A ring's hull is its whole disc, so the ray crossing its wall walks down inside its
    /// contour bound; a finger's hull goes no further in that direction than the finger's own inner face, so a
    /// finger's walk runs on under powder past it. Only the top layer shrinks, so the cantilever's curling part ends
    /// where the walk exceeds the contour bound, but not before the ray's exit - see WalkTrace.Finish. The cap node
    /// marks that end, Ray.CapDistance.
    /// </summary>
    /// <param name="contourPaths">Per result, the contour path its analysis point was sampled from.</param>
    public void WalkDownTiltedWalls(List<PointRays> results, List<Path64> contourPaths, double connectivityLayerDistanceMm)
    {
        double rayBoundMm = RayBoundMm;
        if (_sliceDepth.Length == 0 || _levelDepth.Length == 0)
            return;
        bool exact = _layerGrid != null;
        double tol = exact ? RayGeometry.SliceContactToleranceMm : ContactTolerance;
        double deepestLevel = _levelDepth[0];
        var visitOrder = SliceVisitOrder(connectivityLayerDistanceMm);
        var contourBounds = RayGeometry.ContourBounds(results, contourPaths, _mmPerUnit);

        for (int i = 0; i < results.Count; i++)
        {
            if (contourPaths[i] == null)
                continue;
            var origin = results[i].AnalysisPoint;
            foreach (var ray in results[i].Rays)
            {
                if (!ray.MaxDepthReachesExit || ray.MaxDepth <= 0 || ray.MaxDepth >= deepestLevel - RayGeometry.SliceContactToleranceMm)
                    continue;
                double contourBound = Math.Min(contourBounds(i, ray.Orientation), rayBoundMm);

                var (dx, dy, _, _) = RayDirection(ray.Orientation);
                var column = Column(origin, ray.Orientation, rayBoundMm);
                int seedSlice = SliceIndexNearestDepth(ray.MaxDepth);
                double reach;
                bool seeded = exact
                    ? ExactReach(_layerGrid!(_sliceLayer[seedSlice]), origin, dx, dy, ray.AnchorDistance + tol, rayBoundMm, out reach)
                    : column.Span(_sliceLayer[seedSlice], ray.AnchorDistance + tol, false, out _, out reach);
                if (!seeded)
                    continue;
                var trace = new WalkTrace(ray.AnchorDistance, ray.MaxDepth);

                foreach (int s in visitOrder)
                {
                    double depth = _sliceDepth[s];
                    if (!(depth > trace.Depth + 1e-9))
                        continue;

                    // Only material touching the stretch the walk stands on carries it on - see
                    // WalkDownTiltedWalls: straight down where the slice holds the walk's position,
                    // out to where its material begins further along where it does not, and the walk ends where
                    // neither - the wall turning back.
                    double nextEntry, nextReach;
                    if (exact)
                    {
                        var slice = _layerGrid!(_sliceLayer[s]);
                        if (!ExactReach(slice, origin, dx, dy, reach + tol, rayBoundMm, out nextReach) || nextReach < trace.Entry - tol)
                            break; // the wall ends here
                        nextEntry = ExactConnectedEntry(slice, origin, dx, dy, trace.Entry, nextReach + tol, rayBoundMm);
                        if (double.IsNaN(nextEntry))
                            break;
                    }
                    else
                    {
                        if (!column.Span(_sliceLayer[s], reach + tol, false, out _, out nextReach) || nextReach < trace.Entry - tol)
                            break; // the wall ends here
                        nextEntry = column.ConnectedEntry(_sliceLayer[s], trace.Entry, reach + tol);
                        if (double.IsNaN(nextEntry))
                            break;
                    }

                    if (!trace.Step(nextEntry, depth))
                        break; // the wall turns back: the walk ends at its first bend
                    reach = nextReach;
                }

                trace.Finish(ray, contourBound, _levelDepth, connectivityLayerDistanceMm);
            }
        }
    }

    // ------------------------------------------------------------------------------------------------------
    // Read off the per-level entries
    // ------------------------------------------------------------------------------------------------------

    /// <summary>
    /// Fills Ray.RampEndDepth. A ray's depth profile rises while it is still inside the feature it started on and
    /// then goes flat as soon as it meets something deep, because the ladder levels are nested and a deep body lies
    /// inside every level above it: the levels between the feature's depth and the body's are all entered at once, at
    /// the anchor - a cliff. That plateau is the body, not the feature, and taking MaxDepth as the far end of the taper
    /// would smear the body's depth back along it.
    ///
    /// The ramp ends at the depth the ray holds up to the cliff: the deepest level it entered before its anchor, where
    /// the levels entered at the anchor go deeper than its own slope could take it - see HeldLevelBeforeCliff. Read on
    /// the levels' final entries, so a bump in front of the body is not its cliff. Until 2026-10-16 a binary search over the
    /// ladder cuts found the ramp end as the deepest cut that still moved the anchor, the knee, held at least 1.5
    /// levels below the ray's own depth. On every reference point the two give the same depth; the search flipped
    /// between the skin and the wall's foot from one layer to the next where a thin skin ran into a thin deep wall.
    /// </summary>
    public void ResolveRampEndDepths(List<PointRays> results)
    {
        foreach (var result in results)
            foreach (var ray in result.Rays)
                ResolveRampEnd(ray);
    }

    // One ray's ramp end - see ResolveRampEndDepths.
    private void ResolveRampEnd(Ray ray)
    {
        if (ray.MaxDepth <= 0 || ray.LevelEntry == null)
            return;
        int held = HeldLevelBeforeCliff(ray, ray.LevelFinalEntry ?? ray.LevelEntry, ray.MaxDepth);
        if (held > 0)
        {
            ray.RampEndDepth = _levelDepth[held];
            ray.RampNextDepth = _levelDepth[held - 1];
        }
    }

    /// <summary>
    /// Samples the real depth profile of every ray it is given - the spider's - and stores it in Ray.DepthProfile.
    /// The cantilever model otherwise joins the tip to the ray's end point with a straight taper. That is exact on a
    /// flat wall at one angle, but a curved underside steepens as it goes down - under a half dome the radial ray
    /// gains depth slowly near the tip and fast further out - and the straight taper then makes the tip far too
    /// thick: 5 to 6 times too stiff for a tip moment at every dome height measured.
    ///
    /// Every ladder level strictly between the surface and the ray's ramp depth gives a sample, where the ray enters
    /// it - or, given fractions, only the level nearest each fraction of the ramp depth. Walked rays are sampled the
    /// same way: the samples describe the part of their lever under the top contour, and the walk continues the
    /// profile from there - under a half dome every cantilever ray of a curve-centre point is walked, so skipping
    /// them would miss the domes entirely.
    ///
    /// Where the depth falls back before the anchor - see FindDepthFalls - the profile follows it: up where a level
    /// is entered, down where it is left, at one distance; past the last fall, the rise to the anchor is sampled as
    /// on a ray that only deepens. Given fractions, the levels' last entries are sampled instead, without the falls.
    /// </summary>
    public void SampleDepthProfiles(List<PointRays> results, IReadOnlyList<double>? fractions)
    {
        foreach (var result in results)
        {
            double stableDepth = result.StableDepth;
            foreach (var ray in result.Rays)
            {
                if (ray.LevelEntry == null)
                    continue;
                double rampDepth = Math.Min(ray.RampEndDepth, stableDepth);
                if (rampDepth <= 0 || ray.AnchorDistance <= 0 || ray.ExitDistance <= 0)
                    continue;

                if (ray.DepthSteps != null && fractions == null)
                {
                    ray.DepthProfile = SteppedProfile(ray, rampDepth);
                    ray.DepthProfileFalls = true;
                    continue;
                }
                var entries = ray.LevelFinalEntry ?? ray.LevelEntry;
                ray.HeldDepth = HeldBeforeCliff(ray, entries, rampDepth);
                var samples = new List<(double, double)>();
                void Sample(int level)
                {
                    double distance = entries[level];
                    if (double.IsPositiveInfinity(distance) || distance <= 0 || distance >= ray.AnchorDistance)
                        return;
                    samples.Add((distance, _levelDepth[level]));
                }
                if (fractions == null)
                {
                    for (int level = 0; level < _levelDepth.Length; level++)
                        if (_levelDepth[level] > 0 && _levelDepth[level] < rampDepth - 1e-9)
                            Sample(level);
                }
                else
                {
                    var used = new HashSet<int>();
                    foreach (double fraction in fractions)
                    {
                        int level = LevelNearestDepth(fraction * rampDepth, rampDepth);
                        if (level >= 0 && used.Add(level))
                            Sample(level);
                    }
                }
                if (samples.Count > 0)
                    ray.DepthProfile = samples.OrderBy(t => t.Item1).ThenByDescending(t => t.Item2).ToArray();
            }
        }
    }

    // The depth a ray holds up to a cliff at its anchor - see Ray.HeldDepth. NaN for no cliff.
    private double HeldBeforeCliff(Ray ray, double[] entries, double rampDepth)
    {
        int held = HeldLevelBeforeCliff(ray, entries, rampDepth);
        return held >= 0 ? _levelDepth[held] : double.NaN;
    }

    // The level a ray holds up to a cliff at its anchor, -1 for no cliff. The levels shallower than the ramp depth that
    // the ray enters within CliffWindowMm of its anchor are entered at the anchor - unless they already lie under the
    // analysis point, which a window longer than the way to the anchor would otherwise take in: a point 0.14mm in front
    // of a stem then had no level before its cliff and became a solid taper to the stem's foot. The deepest level
    // entered before is the one it holds, the top layer itself, depth 0, among them. A cliff is a step deeper than the ray's own slope
    // could make: the deepest level entered at the anchor lies more than one ladder step below the held level's depth
    // carried on to the anchor at the slope the ray reached it with - from the level before it, 0 for a skin held from
    // the start. On a steep ramp the last levels come within the window too, 0.17mm apart on a 30 degree finger near
    // its tip, but no deeper than its slope takes them; a wall under a skin is 25mm deeper.
    private int HeldLevelBeforeCliff(Ray ray, double[] entries, double rampDepth)
    {
        double atAnchor = ray.AnchorDistance - ParallelStabilityAnalyser.CliffWindowMm;
        int deepestAtAnchor = -1;
        for (int level = 0; level < _levelDepth.Length; level++)       // deepest first
        {
            if (_levelDepth[level] >= rampDepth - 1e-9)
                continue;
            if (entries[level] >= atAnchor && entries[level] > 0)
            {
                if (deepestAtAnchor < 0)
                    deepestAtAnchor = level;
                continue;
            }
            if (deepestAtAnchor < 0)
                return -1;

            double entered = Math.Max(entries[level], 0), slope = 0;
            int before = level + 1;
            if (before < _levelDepth.Length && !double.IsPositiveInfinity(entries[before]) && Math.Max(entries[before], 0) < entered)
                slope = (_levelDepth[level] - _levelDepth[before]) / (entered - Math.Max(entries[before], 0));
            double carried = _levelDepth[level] + slope * (ray.AnchorDistance - entered);
            double step = _levelDepth[deepestAtAnchor] - (deepestAtAnchor + 1 < _levelDepth.Length ? _levelDepth[deepestAtAnchor + 1] : 0);
            return _levelDepth[deepestAtAnchor] > carried + step ? level : -1;
        }
        return -1;
    }

    // The profile of a ray whose depth falls back, in order along it: each step up where a level is entered, and each
    // fall as two points at one distance, the depth before and after. Past the last fall the rise to the anchor is
    // sampled as SampleDepthProfiles samples a ray that only deepens - the levels short of the ramp depth, at a cliff
    // the deepest of them.
    private (double Distance, double Depth)[] SteppedProfile(Ray ray, double rampDepth)
    {
        var steps = ray.DepthSteps!;
        int levels = _levelDepth.Length;
        double DepthOf(int level) => level < levels ? _levelDepth[level] : 0;
        double lastFall = double.NegativeInfinity;
        for (int j = 1; j < steps.Length; j++)
            if (steps[j].Level > steps[j - 1].Level)
                lastFall = steps[j].Distance;
        var profile = new List<(double, double)>();
        int previous = levels;
        foreach (var (distance, level) in steps)
        {
            if (distance > 0 && distance < ray.AnchorDistance)
            {
                if (level > previous)
                {
                    profile.Add((distance, DepthOf(previous)));
                    profile.Add((distance, DepthOf(level)));
                }
                else if (distance <= lastFall || DepthOf(level) < rampDepth - 1e-9)
                    profile.Add((distance, DepthOf(level)));
                else
                {
                    // a cliff past the ramp depth: the deepest of the levels it enters short of that
                    for (int k = level; k < previous; k++)
                        if (DepthOf(k) > 0 && DepthOf(k) < rampDepth - 1e-9 && DepthOf(k) > DepthOf(previous))
                        {
                            profile.Add((distance, DepthOf(k)));
                            break;
                        }
                }
            }
            previous = level;
        }
        return profile.ToArray();
    }

    private int LevelNearestDepth(double target, double rampDepth)
    {
        int best = -1;
        double bestDelta = double.MaxValue;
        for (int i = 0; i < _levelDepth.Length; i++)
        {
            double depth = _levelDepth[i];
            if (depth <= 0 || depth >= rampDepth - 1e-9)
                continue;
            double delta = Math.Abs(depth - target);
            if (delta < bestDelta) { bestDelta = delta; best = i; }
        }
        return best;
    }

    // ------------------------------------------------------------------------------------------------------
    // Shrinkage factorization
    // ------------------------------------------------------------------------------------------------------

    /// <summary>
    /// Every spider ray's shrinkage factors, from fans of rays cast on the region's edges: the balance of the top layer
    /// around the middles of the ray's overhang and mid region - see RayGeometry.FactorizeTipSide. The point's own fan
    /// gives the edge behind the point.
    /// </summary>
    /// <param name="contourPoints">Each result's contour point, the free edge its analysis point sits in from - see
    /// RayGeometry.FactorizeTipSide.</param>
    public List<FactorizedPointRays> Factorize(List<PointRays> originalResults, LayerRegion region,
        int rayCount, double contourOffset, IReadOnlyList<Point64>? contourPoints = null)
    {
        var edgeGrid = EdgeGridOf(region);
        double maxUnits = RayBoundMm / _mmPerUnit;
        double angleStep = Math.PI * 2 / rayCount;
        var cos = new double[rayCount];
        var sin = new double[rayCount];
        for (int d = 0; d < rayCount; d++)
            (cos[d], sin[d], _, _) = RayDirection(d * angleStep);

        RayFan Fan(double px, double py)
        {
            var orientation2Distance = new List<(double, double)>(rayCount);
            bool inside = edgeGrid.Inside(px, py);
            for (int d = 0; d < rayCount; d++)
                orientation2Distance.Add((d * angleStep, inside ? edgeGrid.FirstCrossing(px, py, cos[d], sin[d], maxUnits) * _mmPerUnit : 0));
            return new RayFan(orientation2Distance);
        }

        var results = new List<FactorizedPointRays>(originalResults.Count);
        for (int k = 0; k < originalResults.Count; k++)
        {
            var original = originalResults[k];
            var origin = original.AnalysisPoint;
            var center = Fan(origin.X, origin.Y);
            double nearestEdge = center.Reaches.Min(q => q.Item2);
            var factorized = new List<FactorizedRay>(original.Rays.Count);
            foreach (var ray in original.Rays)
            {
                int opposite = ((int)Math.Round(ray.Orientation / angleStep) + rayCount / 2) % rayCount;
                double edgeBehind = Math.Min(center.Reaches[opposite].Item2, 2 * nearestEdge);
                var (normal, offset) = RayGeometry.InwardNormal(origin, contourPoints?[k], ray.Orientation, _mmPerUnit);
                var (overhang, mid, midSide) = RayGeometry.RegionMiddles(ray, normal, offset, edgeBehind);
                // the middles where they are, not rounded to whole units
                double rx = Math.Cos(ray.Orientation) / _mmPerUnit, ry = Math.Sin(ray.Orientation) / _mmPerUnit;
                RayFan FanAlongRay(double distance) => Fan(origin.X + rx * distance, origin.Y + ry * distance);
                double overhangFactor = RayGeometry.FactorizeTipSide(FanAlongRay(overhang).Reaches, normal);
                double midFactor = double.IsNaN(mid) ? 1.0
                    : RayGeometry.FactorizeTipSide(FanAlongRay(mid).Reaches, normal, midSide);
                factorized.Add(new FactorizedRay(ray, midFactor, overhangFactor));
            }
            results.Add(new FactorizedPointRays(factorized, origin, original.StableDepth));
        }
        return results;
    }
}
