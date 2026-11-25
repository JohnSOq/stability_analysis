using Clipper2ZLib;

namespace StabilityAnalysis;

internal static class SwitchOptionChoice
{
    /// <summary>
    /// The switches a point takes, chosen by the deflection they leave rather than each on its own tip stiffness: two
    /// connections that are weak each, to supports on either side, hold the point's tilt together and are taken
    /// together. Every group's options are the valid supports of its ray, so there is no other preference before -
    /// not the shortest path, not the stiffest. All unfactorized: the factors scale a cantilever's curl and anchor
    /// rotation, not its stiffness; on a straight edge they are about 1, and only the chosen rays are factorized after.
    /// Each cantilever only adds its share to the point's system, so a set of choices costs a sum and one solve. From
    /// each group on its option that alone - every other group on its default - leaves the lowest deflection, and from
    /// every group on its default, each step makes the one change that lowers the deflection most, until none does;
    /// the lower of the two ends wins. Starting with every group switched, two switches that only hold the point
    /// together - to supports on either side - stay together. A Required group never takes its default, and starts the
    /// descent from defaults on its best option alone. Returns each group's choice: 0 its default, j its option j - 1.
    /// </summary>
    /// <param name="assemble">The point's rays for a set of choices, in the order the deflection sums them.</param>
    internal static int[] ChooseSwitchOptionsByDeflection(IReadOnlyList<SwitchOptions> groups, Func<int[], IEnumerable<Cantilever>> assemble,
        Func<FactorizedCantilever, (double[] stiffness, double[] load)> contribution)
    {
        var chosen = new int[groups.Count];
        if (groups.All(g => g.Options.Count == 0))
            return chosen;
        var shares = new Dictionary<Cantilever, (double[] stiffness, double[] load)>(ReferenceEqualityComparer.Instance);
        double Deflection(int[] choice)
        {
            var k = new double[6];
            var f = new double[3];
            bool any = false;
            foreach (var ray in assemble(choice))
            {
                if (!shares.TryGetValue(ray, out var share))
                    shares[ray] = share = contribution(new FactorizedCantilever(ray, 1));
                any = true;
                for (int m = 0; m < 6; m++) k[m] += share.stiffness[m];
                for (int m = 0; m < 3; m++) f[m] += share.load[m];
            }
            double w = any ? CantileverModel.Solve3x3Symmetric(k, f) : double.NaN;
            return double.IsFinite(w) ? w : double.PositiveInfinity;
        }
        (int[] choice, double deflection) Descend(int[] choice)
        {
            double current = Deflection(choice);
            while (true)
            {
                int bestGroup = -1, bestOption = 0;
                double best = current;
                for (int g = 0; g < groups.Count; g++)
                {
                    int was = choice[g];
                    for (int j = 0; j <= groups[g].Options.Count; j++)
                    {
                        if (j == was || (j == 0 && groups[g].Required))
                            continue;
                        choice[g] = j;
                        double w = Deflection(choice);
                        if (w < best - 1e-12)
                            (bestGroup, bestOption, best) = (g, j, w);
                    }
                    choice[g] = was;
                }
                if (bestGroup < 0)
                    return (choice, current);
                choice[bestGroup] = bestOption;
                current = best;
            }
        }
        var switchedStart = new int[groups.Count];
        for (int g = 0; g < groups.Count; g++)
        {
            double best = double.PositiveInfinity;
            for (int j = 1; j <= groups[g].Options.Count; j++)
            {
                chosen[g] = j;
                double w = Deflection(chosen);
                if (switchedStart[g] == 0 || w < best - 1e-12)
                    (switchedStart[g], best) = (j, w);
            }
            chosen[g] = 0;
        }
        var fromSwitched = Descend(switchedStart.ToArray());
        // a group that has to be switched starts on its own best support, as it does from switched
        var fromDefaults = Descend(groups.Select((group, g) => group.Required ? switchedStart[g] : 0).ToArray());
        return fromSwitched.deflection <= fromDefaults.deflection ? fromSwitched.choice : fromDefaults.choice;
    }

    /// <summary>
    /// Whether a point's own curved path, across the top layer from the analysis point A to where it drops below it, or
    /// its curved path anchor E where that lies in the top layer, passes through material of another region of the top
    /// layer: a support the field joins to the point's region across powder, its cells taking in what only touches
    /// them. On the pin wedges the top of a pin 0.08mm beside the edge, which it reaches 0.2mm higher: a cantilever
    /// from A to it read the pin's whole depth from A on, and every point of the layer under a row of pins dropped,
    /// some below zero.
    /// </summary>
    internal static bool OwnPathLeavesRegion(Point64 a, IReadOnlyList<CurvedPathAnchorDistanceField.SavedField> fields, LayerProbe layerProbe,
        LayerRegion region, Cantilever option)
    {
        var top = fields[^1];
        double ax = a.X * StabilityAnalyser.MmPerClipperUnit, ay = a.Y * StabilityAnalyser.MmPerClipperUnit;
        foreach (var (x, y) in top.CurvedPathWalk(ax, ay, fields.Count > 1 ? fields[^2] : null))
            if (layerProbe.InAnotherRegion(region, x, y))
                return true;
        return !double.IsNaN(option.CurvedPathAnchorX) && top.HasCell(option.CurvedPathAnchorX, option.CurvedPathAnchorY)
               && layerProbe.InAnotherRegion(region, option.CurvedPathAnchorX, option.CurvedPathAnchorY);
    }

    /// <summary>
    /// How far a cantilever connects its point, mm, as it is compared with the point's own curved path - see
    /// StabilityAnalysisSettings.OwnPathConnectionFactor: a switch option's switch distance and path on from there, a
    /// walked ray's walk, any other ray's distance to where it reaches probe depth.
    /// </summary>
    internal static double ConnectionLength(Cantilever r) =>
        !double.IsNaN(r.SwitchPointDistance) || (!double.IsNaN(r.WalkEndDepth) && r.WalkLength > 0) ? r.WalkLength : r.AnchorDistance;
}
