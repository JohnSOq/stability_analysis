using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
    /// <summary>
    /// Fills Cantilever.RampEndDepth. A ray's depth profile rises while it is still inside the feature it started on
    /// and then goes flat as soon as it meets something deep, because the levels are nested and a deep body lies
    /// inside every level above it: the levels between the feature's depth and the body's are all entered at once, at
    /// the anchor - a cliff. That plateau is the body, not the feature, and taking DepthBeforeLayerExit as the far end
    /// of the taper would smear the body's depth back along it.
    ///
    /// The ramp ends at the depth the ray holds up to the cliff: the deepest level it entered before its anchor, where
    /// the levels entered at the anchor go deeper than its own slope could take it - see HeldLevelBeforeCliff. Read on
    /// the levels' final entries, so a bump in front of the body is not its cliff. Until 2026-10-16 a binary search
    /// over the level cuts found the ramp end as the deepest cut that still moved the anchor, the knee, held at least
    /// 1.5 levels below the ray's own depth. On every reference point the two give the same depth; the search flipped
    /// between the skin and the wall's foot from one layer to the next where a thin skin ran into a thin deep wall.
    /// </summary>
    public void ResolveRampEndDepths(List<PointCantilevers> results)
    {
        foreach (var result in results)
            foreach (var ray in result.Rays)
                ResolveRampEnd(ray);
    }

    // One ray's ramp end - see ResolveRampEndDepths.
    private void ResolveRampEnd(Cantilever ray)
    {
        if (ray.DepthBeforeLayerExit <= 0 || ray.LevelEntry == null)
            return;
        int held = HeldLevelBeforeCliff(ray, ray.LevelFinalEntry ?? ray.LevelEntry, ray.DepthBeforeLayerExit);
        if (held > 0)
        {
            ray.RampEndDepth = _levelDepth[held];
            ray.CliffStartDepth = _levelDepth[held - 1];
        }
    }

    /// <summary>
    /// Samples the real depth profile of every ray it is given - the spider's - and stores it in
    /// Cantilever.DepthProfile. The cantilever model otherwise joins the tip to the ray's end point with a straight
    /// taper. That is exact on a flat wall at one angle, but a curved underside steepens as it goes down - under a half
    /// dome the radial ray gains depth slowly near the tip and fast further out - and the straight taper then makes the
    /// tip far too thick: 5 to 6 times too stiff for a tip moment at every dome height measured.
    ///
    /// Every level strictly between the surface and the ray's ramp depth gives a sample, where the ray enters
    /// it. Walked rays are sampled the
    /// same way: the samples describe the part of their lever under the top contour, and the walk continues the
    /// profile from there - under a half dome every cantilever ray of a curve-centre point is walked, so skipping
    /// them would miss the domes entirely.
    ///
    /// Where the depth falls back before the anchor - see FindDepthFalls - the profile follows it: up where a level
    /// is entered, down where it is left, at one distance; past the last fall, the rise to the anchor is sampled as
    /// on a ray that only deepens.
    /// </summary>
    public void SampleDepthProfiles(List<PointCantilevers> results)
    {
        foreach (var result in results)
        {
            double deepestBeforeLayerExit = result.DeepestBeforeLayerExit;
            foreach (var ray in result.Rays)
            {
                if (ray.LevelEntry == null)
                    continue;
                double rampDepth = Math.Min(ray.RampEndDepth, deepestBeforeLayerExit);
                if (rampDepth <= 0 || ray.AnchorDistance <= 0 || ray.LayerExitDistance <= 0)
                    continue;

                if (ray.DepthSteps != null)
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
                for (int level = 0; level < _levelDepth.Length; level++)
                    if (_levelDepth[level] > 0 && _levelDepth[level] < rampDepth - 1e-9)
                        Sample(level);
                if (samples.Count > 0)
                    ray.DepthProfile = samples.OrderBy(t => t.Item1).ThenByDescending(t => t.Item2).ToArray();
            }
        }
    }

    // The depth a ray holds up to a cliff at its anchor - see Cantilever.HeldDepth. NaN for no cliff.
    private double HeldBeforeCliff(Cantilever ray, double[] entries, double rampDepth)
    {
        int held = HeldLevelBeforeCliff(ray, entries, rampDepth);
        return held >= 0 ? _levelDepth[held] : double.NaN;
    }

    // The level a ray holds up to a cliff at its anchor, -1 for no cliff. The levels shallower than the ramp depth that
    // the ray enters within CliffWindowMm of its anchor are entered at the anchor - unless they already lie under the
    // analysis point, which a window longer than the way to the anchor would otherwise take in: a point 0.14mm in front
    // of a stem then had no level before its cliff and became a solid taper to the stem's foot. The deepest level
    // entered before is the one it holds, the top layer itself, depth 0, among them. A cliff is a step deeper than the
    // ray's own slope could make: the deepest level entered at the anchor lies more than one level step below the held
    // level's depth carried on to the anchor at the slope the ray reached it with - from the level before it, 0 for a
    // skin held from the start. On a steep ramp the last levels come within the window too, 0.17mm apart on a 30 degree
    // finger near its tip, but no deeper than its slope takes them; a wall under a skin is 25mm deeper.
    private int HeldLevelBeforeCliff(Cantilever ray, double[] entries, double rampDepth)
    {
        double atAnchor = ray.AnchorDistance - CliffWindowMm;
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
    private (double Distance, double Depth)[] SteppedProfile(Cantilever ray, double rampDepth)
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

    // How far before its anchor a ray may enter a level and still count as entering it at the anchor, the cliff into a
    // deeper body - see LayerProbe.HeldLevelBeforeCliff: one melt track's width. A real cliff is that blurred in the
    // part, and a cell or three on the depth grid.
    private const double CliffWindowMm = 0.15;
}
