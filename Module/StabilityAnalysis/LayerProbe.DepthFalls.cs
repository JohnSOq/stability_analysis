using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
    // How finely a level's fall or return along a ray is placed, by bisection on the layers' own boundaries: one
    // unit of the coordinates.
    private const double DepthStepMm = 1e-3;

    [ThreadStatic] private static List<double>? t_ft, t_fr;

    /// <summary>
    /// Where the depth under the given rays - the spider's - falls back before their anchors: over a support or a
    /// rib under a cantilever, the material deepens and thins again behind it. Fills Cantilever.DepthSteps and
    /// Cantilever.LevelFinalEntry for every ray it does so on and resolves its ramp end again on the final entries -
    /// see ResolveRampEndDepths. The first entries alone say a level holds from where it is first entered on, which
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
    public void FindDepthFalls(List<PointCantilevers> results, ISet<Cantilever> skip)
    {
        foreach (var result in results)
            foreach (var ray in result.Rays)
            {
                if (ray.LevelEntry == null || ray.DepthBeforeLayerExit <= 0 || skip.Contains(ray))
                    continue;
                int deepest = Array.FindIndex(ray.LevelEntry, e => !double.IsPositiveInfinity(e));
                if (deepest < 0 || !FindDepthFalls(ray, result.AnalysisPoint, deepest))
                    continue;
                ray.RampEndDepth = ray.DepthBeforeLayerExit;
                ray.CliffStartDepth = double.PositiveInfinity;
                ResolveRampEnd(ray);
            }
    }

    // One ray: whether its depth falls back before its anchor, and if so its steps and final entries.
    private bool FindDepthFalls(Cantilever ray, Point64 origin, int deepest)
    {
        var entry = ray.LevelEntry!;
        int levels = _levelRun.Length;
        double anchor = entry[deepest];
        var (dx, dy) = RayDirection(ray.Angle);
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

        var steps = new List<(double Distance, int Level)>();

        // Up to the cell before the first fall the first entries hold, exactly.
        double known = first > 0 ? Middle(first - 1) : 0;
        for (int k = levels - 1; k >= deepest; k--)
            if (entry[k] > 0 && entry[k] <= known && (steps.Count == 0 || entry[k] > steps[^1].Distance))
                steps.Add((entry[k], k));
            else if (entry[k] > 0 && entry[k] <= known)
                steps[^1] = (steps[^1].Distance, k);
        int current = Expected(known);

        // From there on cell by cell, the layers asked where a cell disagrees - two cells in a row: one alone is the
        // cells' own noise. Rising into levels the ray has not held before, their first entries say where, exactly.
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
                AddLevelCrossings(px, py, dx, dy, entry, steps, known, current, t, level);
                current = level;
            }
            known = t;
        }
        // the levels are nested: every one holds at the anchor
        if (current != deepest)
            AddLevelCrossings(px, py, dx, dy, entry, steps, known, current, anchor, deepest);

        var final = (double[])entry.Clone();
        for (int j = 0; j < steps.Count; j++)
            for (int k = steps[j].Level; k < (j > 0 ? steps[j - 1].Level : levels); k++)
                final[k] = steps[j].Distance;
        ray.LevelFinalEntry = final;
        ray.DepthSteps = steps.ToArray();
        return true;
    }

    // Where the level under a ray changes from one to another between a and b - the level at a, the level at b: for
    // every level crossed, where it is crossed, added to steps; at one distance where they all change together.
    private void AddLevelCrossings(double px, double py, double dx, double dy, double[] entry, List<(double Distance, int Level)> steps,
        double a, int from, double b, int to)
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
            var edges = _layerGrid(_levelBirth[k]);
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
}
