using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// The ray casts for one analysed layer, on a DepthMap: every analysis point's fan of rays, where each ray's taper
/// ends, the walk down tilted walls slice by slice, and the long fans of the shrinkage factorization. One march
/// along a ray gives it everything about depth at once - for every level of the graded levels, where the ray first
/// enters it - and the ray's depth and anchor, the ramp end and the depth profile samples are read off that.
///
/// The cells only say roughly where things happen: every boundary that decides a result - a ray's exit, where it
/// enters a level, where a slice walked down begins and ends - is taken from the layers' own edges, so the grid's
/// resolution does not show in the results.
/// </summary>
public sealed partial class LayerProbe
{
    private readonly DepthMap _map;
    private readonly int _layer;
    private readonly double _mmPerUnit;
    private readonly double[] _levelDepth;      // deepest first, the top layer (0) last
    private readonly int[] _levelRun;           // run length each level requires: the layers from its birth layer up
    private readonly int[] _levelBirth;
    private readonly Func<int, EdgeGrid> _layerGrid;    // a raw layer's boundary, for everything decided exactly
    private readonly double[] _sliceDepth;      // slices, deepest first
    private readonly int[] _sliceLayer;
    private readonly Dictionary<int, EdgeGrid> _edgeGrids = new();
    private readonly object _edgeGridLock = new();

    public LayerProbe(DepthMap map, int layer, IReadOnlyList<(double depth, int birthLayer)> levels,
        IReadOnlyList<(double depth, int layer)> slices, double mmPerUnit, Func<int, EdgeGrid> layerGrid)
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

    /// <summary>
    /// How far any march along a ray may go, in mm: the depth map's diagonal. The map covers the whole part, so no
    /// ray inside it - in the top layer or walking down below it - is longer, and a ray ends where the part does:
    /// at the contour, or where its walk stops. This bounds nothing the model sees; it keeps a march finite that
    /// leaves the grid without crossing a boundary. Until 2026-10-15 rays were capped at 100mm instead, which cut short
    /// the anchor region of every ray running further than that, and lost the anchor of any lever longer than it.
    /// </summary>
    private double RayBoundMm => Math.Sqrt((double)_map.Nx * _map.Nx + (double)_map.Ny * _map.Ny) * _map.Cell * _mmPerUnit;

    /// <summary>Edge grids of the top layer's regions built beforehand, by region index - see EdgeGridOf.</summary>
    internal void UseRegionEdgeGrids(IReadOnlyDictionary<int, EdgeGrid> grids)
    {
        lock (_edgeGridLock)
            foreach (var (index, grid) in grids)
                _edgeGrids[index] = grid;
    }

    internal EdgeGrid EdgeGridOf(LayerRegion region)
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
    /// grazing an edge leaves it by a tenth of a millimetre; the reference values were made with it.
    /// </summary>
    private (double dx, double dy) RayDirection(double angle)
    {
        double unit = Math.Round(1.0 / _mmPerUnit);
        double ux = Math.Round(unit * Math.Cos(angle), MidpointRounding.AwayFromZero);
        double uy = Math.Round(unit * Math.Sin(angle), MidpointRounding.AwayFromZero);
        double length = Math.Sqrt(ux * ux + uy * uy);
        return (ux / length, uy / length);
    }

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

    /// <summary>The raw layer nearest a depth below the top layer, mm.</summary>
    internal int LayerAtDepth(double depthMm)
    {
        if (!(depthMm > 0))
            return _layer;
        // the deepest-numbered layer at least that deep: depth falls as the layer rises
        int lo = 0, hi = _layer;
        if (DepthOfLayer(0) < depthMm)
            return 0;
        while (lo < hi)
        {
            int mid = (lo + hi + 1) / 2;
            if (DepthOfLayer(mid) >= depthMm) lo = mid; else hi = mid - 1;
        }
        return lo < _layer && depthMm - DepthOfLayer(lo + 1) < DepthOfLayer(lo) - depthMm ? lo + 1 : lo;
    }

    /// <summary>The depth of a level by its index, deepest first; 0 for the index past the last, none.</summary>
    public double LevelDepth(int level) => level < _levelDepth.Length ? _levelDepth[level] : 0;

    /// <summary>The deepest level of the graded levels: the probe depth, or the part's bottom where it is
    /// shallower.</summary>
    public double ProbeDepth => _levelDepth.Length > 0 ? _levelDepth[0] : 0;

    // How far below the top layer a layer lies, mm: between the slices around it, the top layer at 0.
    private double DepthOfLayer(int layer)
    {
        double aboveLayer = _layer, aboveDepth = 0;
        for (int s = _sliceLayer.Length - 1; s >= 0; s--)
        {
            if (_sliceLayer[s] == layer)
                return _sliceDepth[s];
            if (_sliceLayer[s] < layer)
            {
                double share = (aboveLayer - layer) / (aboveLayer - _sliceLayer[s]);
                return aboveDepth + (_sliceDepth[s] - aboveDepth) * share;
            }
            (aboveLayer, aboveDepth) = (_sliceLayer[s], _sliceDepth[s]);
        }
        return aboveDepth;
    }

    // The depth of the column at a point of the top layer: the deepest level its run reaches, 0 off material.
    private double DepthNear(double x, double y)
    {
        double run = RunNear(x, y);
        if (!double.IsNaN(run))
            for (int l = 0; l < _levelRun.Length; l++)
                if (_levelRun[l] <= run + 1e-9)
                    return _levelDepth[l];
        return 0;
    }

    /// <summary>Whether a region of this layer, by its LayerRegion.Index, is joined to the build plate - see
    /// DepthMap.RegionReachesPlate.</summary>
    public bool RegionReachesPlate(int regionIndex) => _map.RegionReachesPlate(regionIndex);
}
