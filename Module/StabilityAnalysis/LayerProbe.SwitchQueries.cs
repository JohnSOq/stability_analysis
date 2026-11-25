using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
    /// <summary>
    /// Whether a point, mm, lies in material of the top layer that is not the region's: another region of the layer,
    /// cut off from it by powder - a pin's top beside a wedge's edge, which the curved path field, its cells taking in
    /// what only touches them, joins to the edge before the pin reaches it.
    /// </summary>
    internal bool InAnotherRegion(LayerRegion region, double xMm, double yMm)
    {
        double x = xMm / _mmPerUnit, y = yMm / _mmPerUnit;
        return _layerGrid(_layer).Inside(x, y) && !EdgeGridOf(region).Inside(x, y);
    }

    // GapUnderTop's answers for this layer's analysis, by the cell's layer and centre in quarter cells.
    private readonly System.Collections.Concurrent.ConcurrentDictionary<(int layer, int x, int y), bool> _gapsUnderTop = new();

    /// <summary>
    /// Whether a square cell of a raw layer, centred at (cx, cy) mm, has material under the top layer with a gap
    /// between: read on the layers' boundaries every stepMm across it, a point where the layer has material, inside the
    /// top layer's outline, where the material from the top layer down stops more than toleranceMm short of the layer -
    /// see ExactRunAt. Where the depth map's level already reaches the layer, so does the column. A point counts only
    /// where the points GapSampleNeighbourMm to either side of it in x and y show the gap as well - see
    /// GapSampleNeighbourMm. Kept for the layer's analysis: the paths of neighbouring points run down the same cells.
    /// </summary>
    internal bool GapUnderTop(int layer, double cxMm, double cyMm, double cellMm, double stepMm, double toleranceMm) =>
        _gapsUnderTop.GetOrAdd((layer, (int)Math.Round(cxMm / cellMm * 4), (int)Math.Round(cyMm / cellMm * 4)), _ =>
        {
            double layerDepth = DepthOfLayer(layer);
            bool GapAt(double qx, double qy)
            {
                double x = qx / _mmPerUnit, y = qy / _mmPerUnit;
                if (!_layerGrid(layer).Inside(x, y))
                    return false;
                double level = DepthAt(qx, qy);
                if (level > 0 && level >= layerDepth - toleranceMm || !_layerGrid(_layer).Inside(x, y))
                    return false;
                int bottom = _layer - ExactRunAt(x, y, cap: _layer - layer + 1) + 1;
                return bottom > layer && layerDepth - DepthOfLayer(bottom) > toleranceMm;
            }
            const double e = GapSampleNeighbourMm;
            int n = Math.Max(1, (int)Math.Ceiling(cellMm / stepMm - 1e-9));
            for (int a = 0; a < n; a++)
                for (int b = 0; b < n; b++)
                {
                    double qx = cxMm + ((a + 0.5) / n - 0.5) * cellMm, qy = cyMm + ((b + 0.5) / n - 0.5) * cellMm;
                    if (GapAt(qx, qy) && GapAt(qx - e, qy) && GapAt(qx + e, qy) && GapAt(qx, qy - e) && GapAt(qx, qy + e))
                        return true;
                }
            return false;
        });

    /// <summary>
    /// How far either side of a GapUnderTop point, in x and y, the gap has to show as well, mm. A point on a vertical
    /// wall lies in material in some slices and not in others - the sliced edge wobbles by a few micrometres - and read
    /// as material under the top layer with powder between: on the slotted IN718 DOE half cone one such point on a slit
    /// wall took a point mid-block from 0.042 to 0.026, its options left on short cantilevers as if under a pin. Far
    /// above that wobble, far below the 0.15mm pins of the pinned probes.
    /// </summary>
    private const double GapSampleNeighbourMm = 0.01;

    /// <summary>
    /// Where along a ray, from its origin to its exit, its depth in the top layer peaks: every stretch where the
    /// depth - the deepest level the column under the ray reaches - stops rising and then falls before the
    /// ray exits; at the start of that stretch, with its depth. Read every stepMm off the cells. Depth still rising
    /// at the exit is no peak: the material runs out there, it does not reach down. Only a real peak counts: the
    /// depth at the origin itself is no rise, the ray has to rise into it; and a fall to no material at all is the
    /// material running out, not a shallower stretch behind a support.
    /// </summary>
    /// <param name="onMaterial">
    /// None past where the ray first leaves the material: for a ray that only looks for supports for another, the
    /// material running out beside that one is none.
    /// </param>
    internal List<(double distance, double depth)> DepthMaximaAlong(Point64 origin, double angle, double exitMm, double stepMm,
        bool onMaterial = false) => DepthMaximaAlong(origin, angle, exitMm, stepMm, out _, onMaterial);

    /// <param name="atExit">
    /// The stretch the depth peaks in at the exit, the material running out there: risen into, and still at its top
    /// where the ray leaves the material for good. Not one of the maxima; null where the depth falls before the exit.
    /// </param>
    /// <param name="pastExit">
    /// For a ray that walked down a wall: the depth past the exit, out to endMm - see WallDepthAt - NaN where there is
    /// none to read. The ray's maxima then run on over the wall as over the top layer, and a support under the wall is
    /// one where it would be under a solid part. Every sample without material is skipped rather than read as a fall:
    /// the top layer's edge at the exit, where the wall carries on, is no maximum.
    /// </param>
    internal List<(double distance, double depth)> DepthMaximaAlong(Point64 origin, double angle, double exitMm, double stepMm,
        out (double distance, double depth)? atExit, bool onMaterial = false, Func<double, double>? pastExit = null, double endMm = double.NaN)
    {
        var (dx, dy) = RayDirection(angle);
        var maxima = new List<(double, double)>();
        double previous = -1, plateauStart = 0;
        bool rising = false;
        atExit = null;
        double Depth(double t) => pastExit != null && t > exitMm ? pastExit(t)
            : DepthNear(origin.X + dx * t / _mmPerUnit, origin.Y + dy * t / _mmPerUnit);
        double last = pastExit != null ? endMm : exitMm;
        for (double t = 0; t <= last; t += stepMm)
        {
            double depth = Depth(t);
            if (pastExit != null && !(depth > 0) && t > 0)
                continue;
            if (onMaterial && depth <= 0 && t > 0)
                break;
            if (depth > 0)
                atExit = null; // the material goes on: any stretch that ran out before was no exit
            if (t > 0 && depth > previous + 1e-9)
            {
                plateauStart = EnteredAt(t - stepMm, t, depth);
                rising = true;
            }
            else if (depth < previous - 1e-9 && rising)
            {
                if (depth > 0)
                    maxima.Add((plateauStart, previous));
                else
                    atExit = (plateauStart, previous);
                rising = false;
            }
            previous = depth;
        }
        if (rising && previous > 0)
            atExit = (plateauStart, previous);
        return maxima;

        // Where between two samples the ray first reaches a depth, cell by cell of the depth map: a support's face, not
        // the first sample past it. A maximum read a step into the support put the switch point - the cantilever's new
        // anchor - up to a step past the face, outside the cliff window before it, and the cantilever took the
        // support's own depth for its section there: along a wedge's edge between two fins, 0.12mm of skin and then a
        // fin, one direction came out 300 times as stiff as its mirror.
        double EnteredAt(double from, double to, double depth)
        {
            double cell = _map.Cell * _mmPerUnit;
            for (double u = from + cell; u < to; u += cell)
                if (Depth(u) >= depth - 1e-9)
                    return u;
            return to;
        }
    }

    /// <summary>
    /// How deep the material under a point past the top layer's exit reaches below the top layer, where a ray walked
    /// down a wall: the depth map's cell there holds the last layer with material and the run ending in it - the
    /// column under the wall. Its bottom, read on the graded levels as DepthNear reads the top layer's columns: a
    /// support under the wall reaches deeper than the wall around it. Only where that column runs through the walked
    /// wall, at wallDepth - the walk's depth there, its pivot on the wall's near face, which on a wall leaning away is
    /// the column's bottom - within toleranceMm; NaN elsewhere: another body over the wall at that point.
    /// </summary>
    internal double WallDepthAt(double xMm, double yMm, double wallDepth, double toleranceMm)
    {
        int ix = (int)Math.Floor((xMm / _mmPerUnit - _map.OriginX) / _map.Cell);
        int iy = (int)Math.Floor((yMm / _mmPerUnit - _map.OriginY) / _map.Cell);
        if (ix < 0 || iy < 0 || ix >= _map.Nx || iy >= _map.Ny)
            return double.NaN;
        int cell = _map.Cells[_map.Index(ix, iy)];
        int last = DepthMap.LastOf(cell);
        if (last < 0 || last >= _layer || DepthOfLayer(last) > wallDepth + toleranceMm
            || DepthOfLayer(last - DepthMap.RunOf(cell) + 1) < wallDepth - toleranceMm)
            return double.NaN;
        // the column's bottom as a run counted from the top layer, as a level's run is
        int run = _layer - last + DepthMap.RunOf(cell);
        for (int l = 0; l < _levelRun.Length; l++)
            if (_levelRun[l] <= run)
                return _levelDepth[l];
        return double.NaN;
    }

    /// <summary>The depth of the column under a ray at a distance along it - see DepthMaximaAlong.</summary>
    internal double DepthAlong(Point64 origin, double angle, double distanceMm)
    {
        var (dx, dy) = RayDirection(angle);
        return DepthNear(origin.X + dx * distanceMm / _mmPerUnit, origin.Y + dy * distanceMm / _mmPerUnit);
    }

    /// <summary>The depth of the column at a point of the top layer, in mm - see DepthMaximaAlong.</summary>
    internal double DepthAt(double xMm, double yMm) => DepthNear(xMm / _mmPerUnit, yMm / _mmPerUnit);

    /// <summary>
    /// Where the support search lines of a ray's sector cross a support: the distances of their depth maxima - see
    /// DepthMaximaAlong - out to endMm, for the ray itself to evaluate as its own switch options. The sector is the
    /// ray's share of a fan of rayCount: eachSide support search lines on either side of it split the sector into 2
    /// eachSide + 1 equal parts, the ray in the middle one - symmetric about the ray, and as far from the next sector's
    /// as from each other - see StabilityAnalysisSettings.SupportSearchLinesEachSide. Only the depth is read along
    /// them, nothing is built.
    /// </summary>
    internal List<double> SupportDistancesBeside(Point64 origin, double angle, double endMm, double stepMm, int rayCount, int eachSide)
    {
        var distances = new List<double>();
        double step = 2 * Math.PI / rayCount / (2 * eachSide + 1);
        for (int j = 1; j <= eachSide; j++)
            foreach (int side in new[] { -1, 1 })
                foreach (var (at, _) in DepthMaximaAlong(origin, angle + side * j * step, endMm, stepMm, onMaterial: true))
                    distances.Add(at);
        return distances;
    }
}
