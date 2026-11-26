using Clipper2ZLib;

namespace StabilityAnalysis;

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

    /// <summary>Non-zero winding of the point, counted along the ray to +x; each edge is counted in the one cell its
    /// crossing falls in.</summary>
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
    /// Whether the region covers some of the square [x0, x1] x [y0, y1], area and not just a touch: a boundary edge
    /// runs through the square's interior, or none does and its centre is inside. Clipping the square against the
    /// whole region cost a millisecond on a large top layer, and it rounded the intersection to the Clipper unit: a
    /// sliver of a corner under about a unit deep came out with no area or with some, as its vertices fell.
    /// </summary>
    public bool CoversSquare(double x0, double y0, double x1, double y1)
    {
        for (int cy = CellY(y0); cy <= CellY(y1); cy++)
            for (int cx = CellX(x0); cx <= CellX(x1); cx++)
            {
                int c = cy * _nx + cx;
                for (int k = _start[c]; k < _start[c + 1]; k++)
                    if (CrossesInterior(_items[k], x0, y0, x1, y1))
                        return true;
            }
        return Inside(0.5 * (x0 + x1), 0.5 * (y0 + y1));
    }

    // Whether edge e passes through the open square: its part within the closed square, clipped Liang-Barsky, has a
    // midpoint strictly inside - a chord across it, not a run along a side or a touch at a corner.
    private bool CrossesInterior(int e, double x0, double y0, double x1, double y1)
    {
        double ax = _x1[e], ay = _y1[e], dx = _x2[e] - ax, dy = _y2[e] - ay;
        double t0 = 0, t1 = 1;
        bool Clip(double p, double q)
        {
            if (p == 0)
                return q >= 0;
            double r = q / p;
            if (p < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
            else { if (r < t0) return false; if (r < t1) t1 = r; }
            return true;
        }
        if (!(Clip(-dx, ax - x0) && Clip(dx, x1 - ax) && Clip(-dy, ay - y0) && Clip(dy, y1 - ay)) || t1 <= t0)
            return false;
        double mx = ax + 0.5 * (t0 + t1) * dx, my = ay + 0.5 * (t0 + t1) * dy;
        return mx > x0 && mx < x1 && my > y0 && my < y1;
    }

    /// <summary>
    /// Distance along the ray from (px, py) in direction (dx, dy), unit length, to the first boundary edge it
    /// crosses, or maxLength if none. Cells are visited in ray order and a crossing is only accepted in the cell
    /// it lies in, so the first cell with one holds the nearest.
    /// </summary>
    public double FirstCrossing(double px, double py, double dx, double dy, double maxLength) =>
        Crossing(px, py, dx, dy, maxLength, out _);

    /// <summary>
    /// Distance along the ray to the first boundary it crosses, +infinity if none within maxLength, and whether
    /// the ray passes into the region there or out of it.
    /// </summary>
    public double NextCrossing(double px, double py, double dx, double dy, double maxLength, out bool entering)
    {
        double t = Crossing(px, py, dx, dy, maxLength, out entering);
        return t < maxLength ? t : double.PositiveInfinity;
    }

    private double Crossing(double px, double py, double dx, double dy, double maxLength, out bool entering)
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
        // A boundary through the start itself is passed over: it is where the ray already is.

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
                        if (t > eps && t > passed + eps && t >= tEnter - eps && t <= tLeave + eps && t < best)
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
                    if (net != 0)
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
