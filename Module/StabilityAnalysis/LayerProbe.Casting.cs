using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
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

    [ThreadStatic] private static List<double>? t_kt, t_kr;

    /// <summary>
    /// Along one ray, from its origin to its exit: where it first enters each level, deepest first -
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
        SampleLevelRuns(px, py, dx, dy, lengthUnits, exitMm, originRun, kt, kr);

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
            // A level that only begins at the exit, where its boundary meets the top layer's, is never entered -
            // one that begins a micron before it is.
            if (double.IsPositiveInfinity(e) || e >= exitMm - CoincidentMm)
                break;
            entry[k] = deepest < levels ? Math.Max(e, entry[deepest]) : e;
            deepest = k;
        }

        if (deepest >= levels)
            return (deepest, false);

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

        if (reaches && deepest > 0)
            deepest = LevelsInExitSliver(px, py, dx, dy, lengthUnits, exitMm, deepest, entry);
        return (deepest, reaches);
    }

    // The run along a ray at its origin, at every cell it enters on to where the deepest level's run is reached, and at
    // its exit: kt the distances (mm), kr the runs there.
    private void SampleLevelRuns(double px, double py, double dx, double dy, double lengthUnits, double exitMm, int originRun,
        List<double> kt, List<double> kr)
    {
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
    }

    // Deeper levels may touch a ray in a sliver at the exit that no cell centre lies in. Counts the layers under the
    // exit point itself, going on down from the deepest level entered, and lets the extra levels in just before the
    // exit: the deepest level the ray enters then.
    private int LevelsInExitSliver(double px, double py, double dx, double dy, double lengthUnits, double exitMm, int deepest,
        double[] entry)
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
        return exact;
    }

    /// <summary>
    /// Casts every analysis point's fan of rays: every ray's top-layer exit, the deepest level
    /// it enters before it, where it enters that level, and whether that level reaches the exit - plus, kept on
    /// the ray for what follows, where it enters every other level.
    /// </summary>
    public List<PointCantilevers> CastRays(List<Point64> analysisPoints, LayerRegion region, int rayCount)
    {
        var edgeGrid = EdgeGridOf(region);
        var results = new List<PointCantilevers>(analysisPoints.Count);

        foreach (var origin in analysisPoints)
        {
            int originRun = ExactRunAt(origin.X, origin.Y);
            bool originInside = edgeGrid.Inside(origin.X, origin.Y);
            var rays = new List<Cantilever>(rayCount);
            for (int r = 0; r < rayCount; r++)
                rays.Add(CastRay(edgeGrid, origin, originRun, originInside, r * Math.PI * 2 / rayCount));

            double deepestBeforeLayerExit = rays.Count == 0 ? 1 : rays.Max(c => c.DepthBeforeLayerExit);
            results.Add(new PointCantilevers(rays, origin, deepestBeforeLayerExit));
        }

        return results;
    }

    // A ray's top-layer exit, the deepest level it enters before it, where, and whether that level reaches the
    // exit; and where it enters every other level.
    private Cantilever CastRay(EdgeGrid edgeGrid, Point64 origin, int originRun, bool originInside, double angle)
    {
        int levels = _levelDepth.Length;
        var (dx, dy) = RayDirection(angle);
        double exitUnits = originInside ? edgeGrid.FirstCrossing(origin.X, origin.Y, dx, dy, RayBoundMm / _mmPerUnit) : 0;

        double exitMm = exitUnits * _mmPerUnit;
        var entry = new double[levels];
        Array.Fill(entry, double.PositiveInfinity);
        int deepest = levels;       // index of the deepest level entered so far; levels = none
        bool reaches = false;
        if (exitUnits > 0)
            (deepest, reaches) = MarchLevels(origin.X, origin.Y, dx, dy, exitUnits, exitMm, entry, originRun);

        Cantilever rep;
        if (deepest < levels && entry[deepest] < exitMm - 1e-9)
            rep = new Cantilever(angle, exitMm, _levelDepth[deepest], entry[deepest],
                _levelDepth[deepest] > 0 && reaches);
        else
            rep = new Cantilever(angle, exitMm, 0, 0);
        if (rep.DepthBeforeLayerExit <= 0)
            rep.HoldsDepthToLayerExit = false;
        rep.LevelEntry = entry;
        return rep;
    }

    /// <summary>Where a ray from origin at angle leaves the top layer, mm, as CastRays finds it; 0 from outside
    /// it.</summary>
    public double ExitAlong(Point64 origin, double angle, LayerRegion region)
    {
        var edgeGrid = EdgeGridOf(region);
        if (!edgeGrid.Inside(origin.X, origin.Y))
            return 0;
        var (dx, dy) = RayDirection(angle);
        return edgeGrid.FirstCrossing(origin.X, origin.Y, dx, dy, RayBoundMm / _mmPerUnit) * _mmPerUnit;
    }
}
