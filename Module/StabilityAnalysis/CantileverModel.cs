using Clipper2ZLib;

namespace StabilityAnalysis;

public class CantileverModel
{
    #region cantilever spider with factorization
    /// <param name="inset">Distance from the contour point in to the analysis point the rays start from, in mm.</param>
    /// <param name="contourPoint">The contour point itself - the real free edge.</param>
    public double ComputeDeflection(FactorizedPointCantilevers rays, StabilityAnalysisSettings settings, double inset, Point64 contourPoint)
    {
        double[] globalStiffnessMatrix = new double[6];//K11, K12, K13,K22, K23, K33
        double[] globalRHS = new double[3];

        // The inward normal: the analysis point sits inset in from the contour point along it.
        double nx = rays.AnalysisPoint.X - contourPoint.X, ny = rays.AnalysisPoint.Y - contourPoint.Y;
        double norm = Math.Sqrt(nx * nx + ny * ny);
        if (norm > 0) { nx /= norm; ny /= norm; }

        foreach (var cantilever in rays.Rays)
        {
            double contourDistanceBeforeAnalysisPoint = norm > 0 ? ContourDistanceBeforeAnalysisPoint(cantilever.Angle, nx, ny, inset) : 0.0;
            AddCantilever(cantilever, settings, rays.DeepestBeforeLayerExit, ref globalStiffnessMatrix, ref globalRHS,inset, contourDistanceBeforeAnalysisPoint);
        }
        return Solve3x3Symmetric(globalStiffnessMatrix, globalRHS);

    }

    /// <summary>
    /// One cantilever's share of its point's system - see ComputeDeflection: its stiffness against the point's
    /// deflection and two tilts (K11, K12, K13, K22, K23, K33) and its load. The point's deflection is the solution of
    /// the sum over its cantilevers, so any set of them is evaluated from these without building one again.
    /// </summary>
    public (double[] stiffness, double[] load) Contribution(FactorizedCantilever ray, StabilityAnalysisSettings settings, double deepestBeforeLayerExit,
        double inset, Point64 analysisPoint, Point64 contourPoint)
    {
        double nx = analysisPoint.X - contourPoint.X, ny = analysisPoint.Y - contourPoint.Y;
        double norm = Math.Sqrt(nx * nx + ny * ny);
        if (norm > 0) { nx /= norm; ny /= norm; }
        var stiffness = new double[6];
        var load = new double[3];
        double contourDistanceBeforeAnalysisPoint = norm > 0 ? ContourDistanceBeforeAnalysisPoint(ray.Angle, nx, ny, inset) : 0.0;
        AddCantilever(ray, settings, deepestBeforeLayerExit, ref stiffness, ref load, inset, contourDistanceBeforeAnalysisPoint);
        return (stiffness, load);
    }

    /// <summary>
    /// How far behind the analysis point, back along a ray, the free edge lies: the analysis point is
    /// inset in from the edge along the inward normal, so a ray at angle alpha to that normal left
    /// the edge inset / cos(alpha) before it. The edge is taken as its tangent at the contour point,
    /// and rays within 60 degrees of lying along it are held at twice the offset, where a tangent says
    /// little about where the real contour is.
    /// </summary>
    internal static double ContourDistanceBeforeAnalysisPoint(double angle, double nx, double ny, double inset)
    {
        double cos = Math.Cos(angle) * nx + Math.Sin(angle) * ny;
        return inset / Math.Max(cos, MinEdgeCosine);
    }

    private const double MinEdgeCosine = 0.5;

    public static double Solve3x3Symmetric(double[] K, double[] F)
    {
        double k00 = K[0], k01 = K[1], k02 = K[2];
        double k11 = K[3], k12 = K[4];
        double k22 = K[5];

        double f0 = F[0], f1 = F[1], f2 = F[2];

        // Cofactors of the symmetric matrix (used both for det and adjugate)
        double c00 = k11 * k22 - k12 * k12;
        double c01 = k12 * k02 - k01 * k22;   // = -(k01*k22 - k12*k02)
        double c02 = k01 * k12 - k11 * k02;

        double det = k00 * c00 + k01 * c01 + k02 * c02;

        // A non-finite determinant means the assembled system was already poisoned - typically an infinite
        // stiffness from a zero-length cantilever. Note Math.Abs(det) < eps does NOT catch this: every
        // comparison against NaN is false, so a NaN determinant would slip through and silently yield a NaN
        // deflection. Report it rather than absorb it: the caller treats NaN as "not evaluated", and the
        // warning makes the underlying geometry problem findable instead of quietly degrading results.
        if (!double.IsFinite(det))
        {
            ReportNonFiniteSystem(K, F, det);
            return double.NaN;
        }

        // Singular only against the matrix's own scale. A fixed 1e-14 took the stiffness of a very soft spider for
        // none: a 48mm cantilever a few tenths deep on GMPPU, whose determinant is that small, came back with no
        // deflection at all - the worst points reported as perfectly stable.
        const double eps = 1e-12;
        if (Math.Abs(det) <= eps * Math.Abs(k00 * k11 * k22))
        {
            return 0;
        }

        double invDet = 1.0 / det;

        // x = K^{-1} * F, using symmetric adjugate (cofactor) matrix
        double deflection = (c00 * f0 + c01 * f1 + c02 * f2) * invDet;

        return deflection;
    }


    // Warnings are capped so a systematic problem cannot bury the console; the count keeps the scale visible.
    private static int _nonFiniteSystemCount;
    private const int MaxNonFiniteWarnings = 20;

    private static void ReportNonFiniteSystem(double[] K, double[] F, double det)
    {
        int n = System.Threading.Interlocked.Increment(ref _nonFiniteSystemCount);
        if (n > MaxNonFiniteWarnings)
            return;
        Console.WriteLine($"WARNING: non-finite stiffness system (#{n}), det={det}. " +
                          $"K=[{string.Join(", ", K.Select(x => x.ToString("G6")))}] " +
                          $"F=[{string.Join(", ", F.Select(x => x.ToString("G6")))}]. Deflection reported as NaN.");
        if (n == MaxNonFiniteWarnings)
            Console.WriteLine($"WARNING: further non-finite stiffness warnings suppressed; check the NaN count in the results.");
    }

    // A cantilever cannot be shorter than this. endDistance is a free length that divides the bending stiffness,
    // so zero gives infinite stiffness and poisons the whole assembled system. Below this the point is
    // effectively sitting on its own anchor and the deflection is negligible anyway, so the floor changes
    // nothing physical - it only removes the singularity.
    private const double MinCantileverLengthMm = 0.001;

    /// <summary>
    /// A cantilever's section as the model builds it: its lever from the free edge, the depth of the prismatic beam
    /// with the same tip deflection under a tip force (only the torsion still uses it - see CantileverStiffness), its
    /// section depths along the lever (the tip first), and where it ends, measured from the analysis point.
    /// </summary>
    private readonly record struct Section(double Lever, double EquivalentUniformDepth, List<(double s, double h)> Nodes, double EndDistance);

    /// <param name="contourDistanceBeforeAnalysisPoint">Distance back along the ray from the analysis point to the free
    /// edge - see ContourDistanceBeforeAnalysisPoint.</param>
    private static Section BuildSection(Cantilever ray, StabilityAnalysisSettings settings, double deepestBeforeLayerExit, double inset, double contourDistanceBeforeAnalysisPoint)
    {
        double anchorDistance = Math.Max(ray.AnchorDistance, MinCantileverLengthMm);
        double endDistance = Math.Max(Math.Max(ray.AnchorDistance, inset), MinCantileverLengthMm);

        // The ray measured one point of its depth profile - rampDepth reached at anchorDistance. The Min is for the
        // degenerate case where the inset floor lifts endDistance past a near-zero anchor, and stops the
        // section being extrapolated to a depth nothing measured.
        // The depth profile is this ray's own, so it runs to where the ray's depth stopped rising - see
        // Cantilever.RampEndDepth. The deeper body the ray runs into beyond is the anchor region, and belongs there
        // rather than in the cantilever's own section.
        double rampDepth = Math.Min(ray.RampEndDepth, deepestBeforeLayerExit);
        double depthAtEnd = Math.Min(rampDepth * endDistance / anchorDistance, rampDepth);

        // A ray on a thin tilted wall that runs on down past the top contour: the walk down that wall found
        // where it pivots and how deep the wall is there, so the cantilever is that lever of that height - see
        // LayerProbe.WalkRays. Both come from the walk, which measured them together.
        if (ray.WalkDepth > 0)
        {
            endDistance = Math.Max(Math.Max(ray.WalkLength, inset), MinCantileverLengthMm);
            depthAtEnd = ray.WalkDepth;
        }

        // A ray whose depth profile was sampled between tip and anchor, or whose walk recorded one past it, or that
        // reaches its anchor in a cliff, follows that profile rather than a straight taper - see
        // LayerProbe.SampleDepthProfiles, Cantilever.WalkProfile, Cantilever.HeldDepth and ProfiledSection.
        if (ray.DepthProfile is { Length: > 0 } || ray.WalkProfile != null || !double.IsNaN(ray.HeldDepth))
            return ProfiledSection(ray, settings, endDistance, contourDistanceBeforeAnalysisPoint, anchorDistance, rampDepth);

        // Everything above is measured from the analysis point, which sits inset in from the edge.
        // The cantilever itself runs from the free edge, where only the melt pool is there, so its span is
        // longer by the way back to it - see ContourDistanceBeforeAnalysisPoint. The anchor region still begins where
        // the lever ends.
        double lever = endDistance + contourDistanceBeforeAnalysisPoint;

        // The outer cantilever is tapered: at the free tip only the pass that just solidified is there, while
        // at the anchored base the whole stable depth carries load. Both ends are stated explicitly rather
        // than folded into one averaged depth, because the bending stiffness and the shrinkage load weight
        // that taper differently.
        double lip = settings.ProcessParameters.PowderMeltPoolDepthMm;
        double anchorDepth = settings.ProcessParameters.PowderMeltPoolDepthMm + depthAtEnd;
        double equivalentUniformDepth = TaperedEquivalentDepth(anchorDepth, lip);
        var taper = new List<(double s, double h)> { (0.0, lip), (lever, anchorDepth) };
        return new Section(lever, equivalentUniformDepth, taper, endDistance);
    }

    /// <summary>
    /// A cantilever's tip stiffness, E = 1, each term from its own depth profile: against a tip force with the tilt
    /// held (a), between force and tilt (b), against a tip moment with the deflection held (d). With s running from
    /// the tip, deflection per tip force is the integral of s^2/I, rotation per tip moment that of 1/I, and the cross
    /// term that of s/I, all over the lever; inverting that 2x2 is exact for any profile within beam theory, and on a
    /// prismatic beam gives 12I/L^3, 6I/L^2, 4I/L.
    ///
    /// The model used to take one equivalent depth for all three terms, the one a prismatic beam needs for the same
    /// tip deflection under a tip force. That keeps a, but on a ray whose thin tip runs into a deep root it puts the
    /// root's depth into d, which belongs to the tip: such a ray held its point's tilt as if it were deep all the way
    /// out. On a half cone 25mm up d came out about a thousand times too stiff, and on GMPPU a direct ray switched
    /// to a near support freed the point's tilt from the long tapered ray it replaced, and deflected it more.
    /// Taking the terms from the profile was tried before and dropped, because the curl moment was kept on the
    /// single depth, 2 I w0 / L^2: much larger than the per-term cantilever's own w0 / Fs, it tripled every knee and
    /// took the 2D sections to 47%. With the moment from the same flexibility - see AddCantilever - a ray left alone
    /// still curls exactly w0.
    /// </summary>
    private static (double a, double b, double d) CantileverStiffness((double F1, double Fs, double Fss, double Area) flex)
    {
        double det = flex.Fss * flex.F1 - flex.Fs * flex.Fs;
        return (flex.F1 / det, flex.Fs / det, flex.Fss / det);
    }

    /// <param name="contourDistanceBeforeAnalysisPoint">Distance back along the ray from the analysis point to the free
    /// edge - see ContourDistanceBeforeAnalysisPoint.</param>
    private void AddCantilever(FactorizedCantilever ray, StabilityAnalysisSettings settings, double deepestBeforeLayerExit,ref double[] globalStiffness,ref double[] globalLoad,double inset, double contourDistanceBeforeAnalysisPoint)
    {
        var process = settings.ProcessParameters;
        var (lever, equivalentUniformDepth, nodes, endDistance) = BuildSection(ray, settings, deepestBeforeLayerExit, inset, contourDistanceBeforeAnalysisPoint);
        var flex = ProfileFlexibility(nodes);
        var (a, b, d) = CantileverStiffness(flex);

        // torsion stiffness, on the single equivalent depth
        double g = RectTorsionConstant(equivalentUniformDepth, process.PowderMeltPoolDepthMm) / (2.0 * (1.0 + PoissonRatio) * lever);

        // Shrinkage: the sheet that re-solidifies in this pass curls every section it lies on - see
        // FreeCurlDeflection, which integrates that curl over the cantilever's own depth profile into how far its
        // free tip curls, w0. A tip moment M bends the cantilever w = M Fs, Fs the integral of s/I - so M = w0 / Fs
        // bends it as far, on any profile; on a prismatic beam that is 2 I w0 / L^2.
        //
        // A pure moment, rather than the tip force and moment that would also reproduce the free tip's rotation: the
        // rays of a point all share its rotation, and two opposite rays whose curvature lies near their tips - every
        // taper from the melt pool - then hold each other into a negative deflection. Along the arc of a dome, where a
        // straight ray only deepens because the arc curves away from it, that turned the curved overhangs negative.
        //
        // Not scaled by how far the TOP layer reaches ahead of the point against how far it reaches behind (the
        // centre factor, removed 2026-10-21): on a thin wall that measures the wall's thickness:
        // 0.74 across 2mm against 0.88 across 4mm on the inward ray, 0.29 against 0.40 at 45 degrees. Once a
        // ray on such a wall is walked down to its base (Cantilever.WalkDepth) its cantilever stands for
        // the whole wall, and a load weighted by the top layer's strip made the 2mm cone deflect three
        // quarters of the 4mm one where the FE has them equal. Measured over all 89 FE reference points,
        // dropping it takes the error from 29.2% to 25.2% of reference RMS - the test's own 13 points from
        // 2.54% to 1.97% - and lifts the half-dome curve centres by 65-73%, the direction the FE wants.
        double curlMoment = FreeCurlDeflection(CurlingPart(nodes, ray, contourDistanceBeforeAnalysisPoint), process.ShrinkageSheetDepthMm, process.Shrinkage) / flex.Fs
                       * ray.OverhangRegionFactor;

        //compute rotation at cantilever base
        // The anchor region starts where the cantilever ends, not at the anchor. Measuring it from the anchor
        // left the stretch between the capped lever and the anchor in neither, and made the driving load
        // depend on where the anchor happened to land rather than on how much material lies beyond the span
        // being analysed.
        double anchorRegionLength = Math.Min(double.IsNaN(ray.AnchorRegionLengthAlongAToE) ? ray.LayerExitDistance - endDistance : ray.AnchorRegionLengthAlongAToE, ray.MaxAnchorRegionLength);
        // The depth the cantilever attaches over, which is its own base section - not the stable depth read
        // at the tip. The 2D reference the anchor's motion is fitted to has the cantilever's root exactly that
        // deep, on a body taken as unbounded below, so the body's own thickness never enters. Using the
        // tip's stable depth made the rotation depend on how much part happened to lie under the point being
        // analysed: on a uniform bar, two points at different heights got 3.00 and 6.12 for a region that is
        // identical in both cases.
        double anchorDepth = nodes[^1].h;
        // A switch option's profile ends in its step down to probe depth at its anchor, which a direct ray's root
        // leaves out - the depth it holds before the cliff into the body. Its root is the depth a field cell, the
        // resolution its path is known to, before that end: on the 30 degree knee with a 12mm block a switch option
        // aimed at the block's edge took the whole block, 10mm down to the plate, as its root where the direct ray
        // beside it took the knee's 7mm, kept half the direct ray's anchor rotation and took the point 3% stiffer.
        if (!double.IsNaN(ray.SwitchPointDistance))
            anchorDepth = Math.Min(anchorDepth, DepthAt(nodes, nodes[^1].s - settings.CurvedPathFieldCellSizeMm));
        double anchorRotation = -AnchorRotation(process, anchorRegionLength, anchorDepth) * ray.AnchorRegionFactor; //negative rotation = tip goes up
        double localTipForce = -(a * lever - b) * anchorRotation;
        double localTipMoment = -curlMoment + (d - b * lever) * anchorRotation;

        //rotate local load to global system
        double c = Math.Cos(ray.Angle);
        double s = Math.Sin(ray.Angle);
        globalStiffness[0] += a;
        globalStiffness[1] += -b * s;
        globalStiffness[2] += b * c;
        globalStiffness[3] += g * c * c + d * s * s;
        globalStiffness[4] += s * c * (g - d);
        globalStiffness[5] += g * s * s + d * c * c;
        globalLoad[0] += localTipForce;
        globalLoad[1] += -s * localTipMoment;
        globalLoad[2] += c * localTipMoment;
    }

    // Poisson's ratio, for the torsion stiffness.
    private const double PoissonRatio = 0.3;

    /// <summary>
    /// A cantilever whose depth follows the ray's sampled profile - free edge, the samples, the ray's end
    /// point at its ramp depth, and for a walked ray on from there to where the walk ended - instead of a
    /// straight taper between edge and end.
    ///
    /// The tip stiffness comes from the flexibility of that profile - see CantileverStiffness. The anchor's rotation
    /// enters through the same stiffness: turning the whole lever rigidly moves the tip by (-theta L, theta) with no
    /// internal force, so holding the tip against it takes K (-theta L, theta). The curl moment comes from the
    /// same profile - see AddCantilever. Torsion keeps the single-depth form, on the depth that gives the same tip
    /// deflection per tip force.
    /// </summary>
    private static Section ProfiledSection(Cantilever ray, StabilityAnalysisSettings settings, double endDistance,
        double contourDistanceBeforeAnalysisPoint, double anchorDistance, double rampDepth)
    {
        var process = settings.ProcessParameters;
        double lip = process.PowderMeltPoolDepthMm;

        // Samples at the same distance - a cliff, every level from the shallow one down entered at once - come
        // deepest first, so the profile steps straight to the deepest of them.
        // Distance and depth along the lever, which runs from the free edge - depth 0, the melt pool alone -
        // and so starts contourDistanceBeforeAnalysisPoint before the analysis point the ray and its samples are
        // measured from. On a straight wall the samples then lie on the straight line from the edge to the end point
        // exactly: the depth already under the analysis point is simply the line's depth there. Measured from the
        // analysis point instead, with depth 0 put there, they sat 0.04-0.08mm above the line on a straight 20 degree
        // finger and stiffened every straight wall.
        double lever = endDistance + contourDistanceBeforeAnalysisPoint;
        var profile = new List<(double s, double depth)> { (0.0, 0.0) };
        // A profile that falls back - over a support or a rib under the cantilever - is taken as it comes, in order
        // along the ray, its steps down at one distance; see LayerProbe.SampleDepthProfiles.
        foreach (var (distance, depth) in ray.DepthProfile ?? Array.Empty<(double, double)>())
        {
            var last = profile[^1];
            if (ray.DepthProfileFalls)
            {
                if (distance < anchorDistance && contourDistanceBeforeAnalysisPoint + distance >= last.s && (contourDistanceBeforeAnalysisPoint + distance > last.s || depth != last.depth))
                    profile.Add((contourDistanceBeforeAnalysisPoint + distance, depth));
            }
            // past a held depth only the cliff at the anchor, entered within its window - see Cantilever.HeldDepth:
            // taken into the profile there, its deepest level made a taper of the skin up to the support's face
            else if (contourDistanceBeforeAnalysisPoint + distance > last.s && distance < anchorDistance && depth > last.depth && depth < rampDepth
                     && (double.IsNaN(ray.HeldDepth) || depth <= ray.HeldDepth))
                profile.Add((contourDistanceBeforeAnalysisPoint + distance, depth));
        }
        // Where the ramp ends in a cliff, its last level was crossed before the anchor, and the depth at the anchor
        // lies between that level and the next one, which the ray only reached at the cliff itself - see
        // Cantilever.CliffStartDepth. The probe sees nothing in between, so taking the level made every such anchor up
        // to one level too shallow - 1.32 instead of 1.54mm on a 20 degree finger - and the anchor's rotation grows
        // as that depth shrinks. The ramp's own slope, carried on to the anchor, finds the depth, held inside that
        // bracket.
        double anchorDepth = rampDepth;
        double nextDepth = Math.Min(ray.CliffStartDepth, ray.DepthBeforeLayerExit);
        if (rampDepth == ray.RampEndDepth && nextDepth > rampDepth && profile.Count >= 2)
        {
            var (s0, d0) = profile[^2];
            var (s1, d1) = profile[^1];
            if (s1 > s0 && d1 > d0)
                anchorDepth = Math.Clamp(d1 + (d1 - d0) / (s1 - s0) * (contourDistanceBeforeAnalysisPoint + anchorDistance - s1), rampDepth, nextDepth);
        }
        // A cliff at the anchor: the ray holds a shallower depth right up to it, and steps down there - see
        // Cantilever.HeldDepth.
        if (!ray.DepthProfileFalls && !double.IsNaN(ray.HeldDepth) && ray.HeldDepth < anchorDepth)
            profile.Add((contourDistanceBeforeAnalysisPoint + anchorDistance, Math.Max(ray.HeldDepth, profile[^1].depth)));
        profile.Add((contourDistanceBeforeAnalysisPoint + anchorDistance, anchorDepth));
        // A walked ray carries on down its wall as the walk found it, which ends at (WalkLength, WalkDepth). A
        // wall that stays thin and then drops into a stem stays thin up to the stem; a straight line to the
        // walk's end would spread the stem's depth back along it. Where the wall drops straight down the
        // profile steps down at one distance.
        if (ray.WalkDepth > anchorDepth && ray.WalkLength >= anchorDistance)
            foreach (var (distance, depth) in ray.WalkProfile ?? new[] { (ray.WalkLength, ray.WalkDepth) })
            {
                // a stretch shallower than the section so far holds its depth there: dropped, the next deeper node
                // joined the last one kept straight to it - on the pin wedges a path 4mm along a one-layer edge strip
                // to a pin ramped from 0.45 to the pin's 29mm across the strip, a cantilever 25 times too stiff
                var last = profile[^1];
                if (depth > last.depth || (depth == last.depth && contourDistanceBeforeAnalysisPoint + distance > last.s))
                    profile.Add((Math.Max(contourDistanceBeforeAnalysisPoint + distance, last.s), depth));
                else if (contourDistanceBeforeAnalysisPoint + distance > last.s)
                    profile.Add((contourDistanceBeforeAnalysisPoint + distance, last.depth));
            }

        // The same profile as section depths over the lever: cut at the lever, or held at the ramp depth
        // beyond the end point where the lever is floored past it.
        // A profile stepping down at the lever itself keeps the step: the depth before it as well as the deepest.
        // Taking only the deepest joined the last point before the lever straight to it.
        var nodes = new List<(double s, double h)>();
        for (int k = 0; k < profile.Count && profile[k].s <= lever; k++)
            nodes.Add((profile[k].s, lip + profile[k].depth));
        if (nodes[^1].s < lever)
            nodes.Add((lever, lip + DepthAlong(profile, lever)));

        // The torsion's equivalent depth: the one a prismatic beam needs for the same tip deflection under a tip
        // force, the integral of s^2/I. On a straight taper that is exactly TaperedEquivalentDepth.
        var flex = ProfileFlexibility(nodes);
        double equivalentUniformDepth = Math.Cbrt(4.0 * lever * lever * lever / flex.Fss);
        return new Section(lever, equivalentUniformDepth, nodes, endDistance);
    }

    // The depth of a piecewise linear profile at a distance; where the profile steps down at that distance, the
    // deepest of the step.
    private static double DepthAlong(List<(double s, double depth)> profile, double at)
    {
        for (int k = 1; k < profile.Count; k++)
        {
            var (s0, d0) = profile[k - 1];
            var (s1, d1) = profile[k];
            if (at < s1)
                return d0 + (d1 - d0) * (at - s0) / (s1 - s0);
        }
        return profile[^1].depth;
    }

    /// <summary>
    /// The part of a cantilever's section depths that the shrinkage curls: out to the curl end, where the walk
    /// first bent back or ran on past the point's own contour - see Cantilever.CurlEndDistance. Beyond it the wall is
    /// no longer one beam with the top layer, so it bends only as the rest of the spider makes it, through the
    /// stiffness.
    /// </summary>
    // The depth of a profile at a distance along it: linear between its nodes, the first of two at one distance - the
    // depth before a step down there.
    private static double DepthAt(List<(double s, double h)> nodes, double at)
    {
        if (at <= nodes[0].s)
            return nodes[0].h;
        for (int i = 1; i < nodes.Count; i++)
            if (nodes[i].s > at)
            {
                var (s0, h0) = nodes[i - 1];
                var (s1, h1) = nodes[i];
                return h0 + (h1 - h0) * (at - s0) / (s1 - s0);
            }
        return nodes[^1].h;
    }

    private static List<(double s, double h)> CurlingPart(List<(double s, double h)> nodes, Cantilever ray, double contourDistanceBeforeAnalysisPoint)
    {
        double curlEnd = contourDistanceBeforeAnalysisPoint + ray.CurlEndDistance;
        if (!(curlEnd < nodes[^1].s))
            return nodes;
        var part = nodes.TakeWhile(node => node.s < curlEnd).ToList();
        part.Add((curlEnd, DepthAlong(nodes, curlEnd)));
        return part;
    }

    /// <summary>Flexibility integrals of a cantilever over a piecewise linear depth profile, E = 1, I =
    /// h^3/12.</summary>
    /// <param name="nodes">Distance from the tip and section depth, the tip first; linear in between.</param>
    /// <returns>F1 = int 1/I, Fs = int s/I, Fss = int s^2/I, Area = int h.</returns>
    public static (double F1, double Fs, double Fss, double Area) ProfileFlexibility(IReadOnlyList<(double s, double h)> nodes)
    {
        double f1 = 0, fs = 0, fss = 0, area = 0;
        for (int k = 1; k < nodes.Count; k++)
        {
            var (s0, h0) = nodes[k - 1];
            var (s1, h1) = nodes[k];
            double length = s1 - s0;
            if (length <= 0)
                continue;
            area += 0.5 * (h0 + h1) * length;

            if (Math.Abs(h1 - h0) < NearlyUniformSegment * Math.Min(h0, h1))
            {
                // Nearly prismatic: the closed form below loses its digits to cancellation, while the
                // integrand is so smooth that five Gauss points are exact to rounding.
                for (int q = 0; q < GaussNodes.Length; q++)
                {
                    double t = 0.5 * (1 + GaussNodes[q]);
                    double sq = s0 + t * length, hq = h0 + t * (h1 - h0);
                    double wq = 0.5 * GaussWeights[q] * length * 12 / (hq * hq * hq);
                    f1 += wq;
                    fs += wq * sq;
                    fss += wq * sq * sq;
                }
                continue;
            }

            // h = alpha + beta s; integrate s^n / h^3 in u = h.
            double beta = (h1 - h0) / length;
            double alpha = h0 - beta * s0;
            f1 += 12 / (2 * beta) * (1 / (h0 * h0) - 1 / (h1 * h1));
            fs += 12 / (beta * beta) * ((-1 / h1 + alpha / (2 * h1 * h1)) - (-1 / h0 + alpha / (2 * h0 * h0)));
            fss += 12 / (beta * beta * beta) * ((Math.Log(h1) + 2 * alpha / h1 - alpha * alpha / (2 * h1 * h1))
                                              - (Math.Log(h0) + 2 * alpha / h0 - alpha * alpha / (2 * h0 * h0)));
        }
        return (f1, fs, fss, area);
    }

    /// <summary>
    /// How far the tip of a free cantilever curls when the sheet re-solidifying on top of it shrinks, E = 1: every
    /// section of depth h bends by kappa = 6 eps ts (h - ts) / h^3, and the tip moves w0 = int kappa s ds. That is
    /// the sheet's force eps ts acting at its eccentricity (h - ts) / 2 from the neutral axis, over h^3 / 12; a
    /// section no deeper than the sheet has no eccentricity and does not curl. ts is ShrinkageSheetDepthMm, not the
    /// powder layer thickness - re-scanning a layer with no new powder adds no thickness and still curls the part.
    ///
    /// The thin tip curls most, so the profile matters. One moment taken from the profile's mean depth, as before,
    /// curled every taper from the melt pool only 0.68 times as far as this integral. On a prismatic beam the two are
    /// the same.
    ///
    /// h is the section's effective depth, not its whole depth - see EffectiveCurlDepth. Over the whole depth the
    /// integral is beam theory, and a clamped 2D plane-stress section of the same cantilever (SingleCantileverTests)
    /// curls further wherever the cantilever is deep for how near it lies to the free edge: a 45 degree taper 0.71 of
    /// the section, a prismatic beam as long as it is deep 0.50, the arc wedges' 40 degree hole sides 0.61-0.65 and
    /// the ball sides as little as 0.18. With the effective depth: tapers 0.90-1.04, prismatic beams 0.85-1.15, hole
    /// sides 0.85-0.92 and ball sides 0.99-1.13.
    /// </summary>
    /// <param name="nodes">Distance from the tip and section depth, the tip first; linear in between.</param>
    public static double FreeCurlDeflection(IReadOnlyList<(double s, double h)> nodes, double ts, double eps)
    {
        double w = 0;
        for (int k = 1; k < nodes.Count; k++)
        {
            var (s0, h0) = nodes[k - 1];
            var (s1, h1) = nodes[k];
            if (s1 <= s0 || Math.Max(h0, h1) <= ts)
                continue;
            // only the part deeper than the sheet curls
            if (h0 < ts) { s0 += (ts - h0) / (h1 - h0) * (s1 - s0); h0 = ts; }
            else if (h1 < ts) { s1 = s0 + (ts - h0) / (h1 - h0) * (s1 - s0); h1 = ts; }
            double slope = Math.Abs(h1 - h0) / (s1 - s0);
            // five Gauss points on pieces no longer than a quarter of their distance from the edge, over which the
            // effective depth's reach changes by less than a quarter, nor than a quarter of the depth over its slope
            for (double a = s0; a < s1;)
            {
                double h = h0 + (h1 - h0) * (a - s0) / (s1 - s0);
                double b = Math.Min(s1, a + Math.Max(ShortestCurlPiece, 0.25 * Math.Min(a, h / slope)));
                for (int q = 0; q < GaussNodes.Length; q++)
                {
                    double sq = a + 0.5 * (1 + GaussNodes[q]) * (b - a);
                    double hq = EffectiveCurlDepth(sq, h0 + (h1 - h0) * (sq - s0) / (s1 - s0));
                    if (hq > ts)
                        w += 0.5 * GaussWeights[q] * (b - a) * (hq - ts) / (hq * hq * hq) * sq;
                }
                a = b;
            }
        }
        return 6 * eps * ts * w;
    }

    /// <summary>
    /// The depth of a section that the sheet's curl bends, s from the free edge: the whole depth h far from the edge,
    /// but no more than the reach r = CurlReachAtEdge + CurlReachPerDistance s near it, h (1 + (h / r)^n)^(-1/n).
    /// The sheet pulls on the top of the section; that pull spreads down into it only over about the distance it has
    /// come from the edge, and material deeper than that does not resist the curl yet. Fitted to the clamped 2D
    /// sections of SingleCantileverTests' linear tapers and prismatic beams; the hole and ball sides were left out
    /// and land as above. The hole sides stay low because their underside steepens towards the root: the sections
    /// there curl more than beam theory although they lie far enough from the edge for the reach not to bind.
    /// </summary>
    public static double EffectiveCurlDepth(double s, double h)
    {
        double reach = CurlReachAtEdge + CurlReachPerDistance * s;
        return h / Math.Pow(1 + Math.Pow(h / reach, CurlReachSharpness), 1 / CurlReachSharpness);
    }

    private const double CurlReachAtEdge = 0.2068, CurlReachPerDistance = 1.8309, CurlReachSharpness = 2.2393;
    private const double ShortestCurlPiece = 0.02;

    private const double NearlyUniformSegment = 0.05;
    private static readonly double[] GaussNodes = { -0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831, 0.9061798459386640 };
    private static readonly double[] GaussWeights = { 0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891 };

    /// <summary>
    /// Equivalent uniform depth of a linearly tapered cantilever: the depth a prismatic beam would need to
    /// reproduce the exact tip deflection of the tapered one. Bending compliance integrates (L-x)^2/h(x)^3,
    /// so it is dominated by the root, and simply averaging the two end depths under-predicts the stiffness
    /// by 30-40% at the tapers seen here.
    /// </summary>
    private static double TaperedEquivalentDepth(double anchorDepth, double lip)
    {
        double r = lip / anchorDepth;
        double d = r - 1.0;
        // J -> 1/3 as the taper vanishes, where the closed form is 0/0; fall back to its series there.
        double J = Math.Abs(d) < 1e-3
            ? 1.0 / 3.0 - 0.25 * d
            : (1.5 + Math.Log(r) + 0.5 * r * r - 2.0 * r) / (d * d * d);
        return anchorDepth / Math.Cbrt(3.0 * J);
    }

    static double RectTorsionConstant(double h, double t)
    {
        double aSide = Math.Max(h, t), bSide = Math.Min(h, t);
        return aSide * bSide * bSide * bSide *
               (1.0 / 3.0 - 0.21 * (bSide / aSide) * (1.0 - Math.Pow(bSide, 4) / (12.0 * Math.Pow(aSide, 4))));
    }


    // How the anchor region turns the cantilever's root as the sheet on it shrinks; beyond about a millimetre from the
    // root the cantilever follows as a rigid body.
    //
    // Fitted to a 2D plane-stress block that stands in for any anchor region: as wide as its length with its far face
    // free, 10mm deep and fixed underneath, the sheet ShrinkageSheetDepthMm deep shrinking over its whole top. On its
    // near face an elastic arm as deep as the cantilever's root (its anchor depth) and four times as long, carrying no
    // sheet: theta is its rigid rotation. The arm is the cantilever's own root holding the face; a face held perfectly
    // flat instead turns 6-18% too little against the fingers, a free face far too much. The block with the arm gives
    // the fingers' rotation to within 0-12%. The rotation goes as 1/anchor depth and saturates with the anchor region
    // length on the scale of the anchor depth: once the anchor region length is a few times the anchor depth, more
    // anchor region adds nothing. Fitted over anchor depths 0.4..4mm and anchor region lengths 0.3..40mm, to within 15%
    // wherever it is not near zero; linear in the sheet's depth and strain.
    //
    // The root also rises as a whole, and the same block gives that lift as eps ts times the logarithm of the anchor
    // region length over anchor depth. It is left out. It is under 4% of the deflection of every 3D part, and nothing
    // at half the 2D points; only in the first millimetre of an overhang does it reach 15%. There it made the single
    // fingers worse and the 30 degree knees better: without it A20 is 10.3% off its 2D sections against 13.7%, K30m20
    // 15.8% against 13.8%. Over all 2D sections the model is 5.69% off without it against 5.81%, over the FE set 11.60%
    // against 11.12%.
    private const double AnchorRotationScale = 4.4933;
    private const double AnchorRotationAnchorRegionLengthFactor = 1.6533;
    private const double AnchorRotationAnchorRegionLengthExponent = 1.3732;

    private double AnchorRotation(ProcessParameters process, double anchorRegionLength, double anchorDepth)
    {
        double saturation = 1.0 - Math.Exp(-Math.Pow(Math.Max(anchorRegionLength, 0.0) / (AnchorRotationAnchorRegionLengthFactor * anchorDepth), AnchorRotationAnchorRegionLengthExponent));
        return AnchorRotationScale * process.Shrinkage * process.ShrinkageSheetDepthMm / anchorDepth * saturation;
    }

    #endregion


}