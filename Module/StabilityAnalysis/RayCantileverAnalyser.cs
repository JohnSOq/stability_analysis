using System.Diagnostics;
using System.Linq;
using Clipper2ZLib;

namespace StabilityAnalysis;

public class RayCantileverAnalyser
{
    #region cantilever spider with factorization
    /// <param name="contourOffset">Distance from the contour point in to the analysis point the rays start from, in mm.</param>
    /// <param name="contourPoint">The contour point itself - the real free edge.</param>
    public double ComputeDeflection(FactorizedRankedRayCastResult rays, StabilityAnalysisSettings settings, double contourOffset, Point64 contourPoint)
    {
        double[] globalStiffnessMatrix = new double[6];//K11, K12, K13,K22, K23, K33
        double[] globalRHS = new double[3];

        // The inward normal: the analysis point sits contourOffset in from the contour point along it.
        double nx = rays.rayCastOrigin.X - contourPoint.X, ny = rays.rayCastOrigin.Y - contourPoint.Y;
        double norm = Math.Sqrt(nx * nx + ny * ny);
        if (norm > 0) { nx /= norm; ny /= norm; }

        foreach (var cantileverRep in rays.Rays)
        {
            double edgeBehind = norm > 0 ? EdgeBehind(cantileverRep.Orientation, nx, ny, contourOffset) : 0.0;
            AddStiffnessAndRHS(cantileverRep, settings, rays.StableDepth, ref globalStiffnessMatrix, ref globalRHS,contourOffset, edgeBehind);
        }
        return Solve3x3Symmetric(globalStiffnessMatrix, globalRHS);

    }

    /// <summary>
    /// How far behind the analysis point, back along a ray, the free edge lies: the analysis point is
    /// contourOffset in from the edge along the inward normal, so a ray at angle alpha to that normal left
    /// the edge contourOffset / cos(alpha) before it. The edge is taken as its tangent at the contour point,
    /// and rays within 60 degrees of lying along it are held at twice the offset, where a tangent says
    /// little about where the real contour is.
    /// </summary>
    private static double EdgeBehind(double orientation, double nx, double ny, double contourOffset)
    {
        double cos = Math.Cos(orientation) * nx + Math.Sin(orientation) * ny;
        return contourOffset / Math.Max(cos, MinEdgeCosine);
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

        const double eps = 1e-14;
        if (Math.Abs(det) < eps)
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

    /// <summary>Number of points whose stiffness system came out non-finite. Should stay at zero.</summary>
    public static int NonFiniteSystemCount => _nonFiniteSystemCount;

    // A cantilever cannot be shorter than this. lDown is a free length that divides the bending stiffness,
    // so zero gives infinite stiffness and poisons the whole assembled system. Below this the point is
    // effectively sitting on its own anchor and the deflection is negligible anyway, so the floor changes
    // nothing physical - it only removes the singularity.
    private const double MinCantileverLengthMm = 0.001;

    /// <param name="edgeBehind">Distance back along the ray from the analysis point to the free edge - see EdgeBehind.</param>
    private void AddStiffnessAndRHS(FactorizedMidRayRep ray, StabilityAnalysisSettings settings, double layerDepth,ref double[] globalStiffness,ref double[] globalLoad,double contourOffset, double edgeBehind)
    {
       
        //compute bending stiffness
        // The free length is where this ray actually reaches its anchor, but never longer than the
        // configured lever - see StabilityAnalysisSettings.CantileverLeverLengthMm for why an uncapped one
        // locks the ratio between two overhang angles. The cap only ever shortens: a ray that anchors early,
        // for instance one running straight into a support rib, keeps its genuinely short lever and the
        // stiffness that comes with it. Letting the cap lengthen such a ray instead handed a point sitting
        // against a rib the full lever arm, and since a base rotation moves the tip by theta*lDown whatever
        // the section, no amount of stiffness from the rib could offset it.
        double measuredAnchor = Math.Max(ray.ClosestMaxDepthIntersection, MinCantileverLengthMm);
        double lDown = Math.Max(Math.Max(ray.LeverLength, contourOffset), MinCantileverLengthMm);

        // The ray measured one point of the taper - layerDepth reached at measuredAnchor - so their ratio is
        // its slope, and re-evaluating at the capped lever keeps the section consistent with the span being
        // used. Because the lever never exceeds the anchor, this only ever interpolates inside geometry the
        // probe actually saw; the Min is for the degenerate case where the contourOffset floor lifts lDown
        // past a near-zero anchor, and stops the section being extrapolated to a depth nothing measured.
        // The taper is this ray's own, so it runs to where the ray's depth stopped rising - see
        // MidRayRep.RampEndDepth. layerDepth (the point's stable depth) still governs midThickness below:
        // the deep body the ray runs into is exactly the mid region, and belongs there rather than in the
        // cantilever's own section.
        double rampDepth = Math.Min(ray.RampEndDepth, layerDepth);
        double depthAtLever = Math.Min(rampDepth * lDown / measuredAnchor, rampDepth);

        // A ray on a thin tilted wall that runs on down past the top contour: the walk down that wall found
        // where it pivots and how deep the wall is there, so the cantilever is that lever of that height - see
        // SimplifiedRayCaster.ExtendTiltedWallLevers. Both come from the walk, which measured them together.
        if (ray.TiltedWallDepth > 0)
        {
            lDown = Math.Max(Math.Max(ray.TiltedWallLeverLength, contourOffset), MinCantileverLengthMm);
            depthAtLever = ray.TiltedWallDepth;
        }

        // A ray whose depth profile was sampled between tip and anchor follows that profile rather than a
        // straight taper - see SimplifiedRayCaster.SampleTaperProfiles and AddProfiledCantilever.
        if (ray.TaperSamples is { Length: > 0 })
        {
            AddProfiledCantilever(ray, settings, lDown, edgeBehind, measuredAnchor, rampDepth, globalStiffness, globalLoad);
            return;
        }

        // Everything above is measured from the analysis point, which sits contourOffset in from the edge.
        // The cantilever itself runs from the free edge, where only the melt pool is there, so its span is
        // longer by the way back to it - see EdgeBehind. The mid region still begins where the lever ends.
        double lever = lDown + edgeBehind;

        // The outer cantilever is tapered: at the free tip only the pass that just solidified is there, while
        // at the anchored base the whole stable depth carries load. Both ends are stated explicitly rather
        // than folded into one averaged depth, because the bending stiffness and the shrinkage load weight
        // that taper differently.
        double hTip = settings.ProcessParameters.PowderMeltPoolDepth;
        double hBase = settings.ProcessParameters.PowderMeltPoolDepth + depthAtLever;
        double hBend = TaperedEquivalentDepth(hBase, hTip);
        var I_eff = hBend * hBend * hBend / 12;
        var a = 12 * I_eff / (lever * lever * lever);
        double b = 6 * I_eff / (lever * lever);
        double d = 4 * I_eff / lever;

        //torsion stiffness
        double nu = 0.3;  // add this if not already present
        double J_eff = RectTorsionConstant(hBend, settings.ProcessParameters.PowderMeltPoolDepth);
        double g = J_eff / (2.0 * (1.0 + nu) * lever);



        //add local stiffness to global stiffness matrix
        double c = Math.Cos(ray.Orientation);
        double s = Math.Sin(ray.Orientation);
        globalStiffness[0] += a;
        globalStiffness[1] += -b*s;
        globalStiffness[2] += b * c;
        globalStiffness[3] += g * c * c + d * s * s;
        globalStiffness[4] += s * c * (g - d);
        globalStiffness[5] += g * s * s + d * c * c;

        // Shrinkage: the sheet that re-solidifies in this pass curls every section it lies on - see
        // ShrinkageTipMoment, which turns that curl, integrated over the cantilever's own depth profile, into
        // the tip moment that bends this cantilever as far.
        //
        // Not scaled by FactorizationDownCenter. That factor balances how far the TOP layer reaches ahead of
        // the point against how far it reaches behind, so on a thin wall it measures the wall's thickness:
        // 0.74 across 2mm against 0.88 across 4mm on the inward ray, 0.29 against 0.40 at 45 degrees. Once a
        // ray on such a wall is walked down to its base (MidRayRep.TiltedWallDepth) its cantilever stands for
        // the whole wall, and a load weighted by the top layer's strip made the 2mm cone deflect three
        // quarters of the 4mm one where the FE has them equal. Measured over all 89 FE reference points,
        // dropping it takes the error from 29.2% to 25.2% of reference RMS - the test's own 13 points from
        // 2.54% to 1.97% - and lifts the half-dome curve centres by 65-73%, the direction the FE wants.
        double m_eff = ShrinkageTipMoment(new[] { (0.0, hTip), (lever, hBase) }, settings.ProcessParameters, I_eff, lever) * DownMiddleFactor(ray, settings);
        double localTipMoment = -m_eff;


        //compute rotation at cantilever base
        // The mid region starts where the cantilever ends, not at the anchor. Measuring it from the anchor
        // left the stretch between the capped lever and the anchor in neither, and made the driving load
        // depend on where the anchor happened to land rather than on how much material lies beyond the span
        // being analysed.
        var midLength = ray.ClosestContourIntersection - lDown;
        // The depth the cantilever attaches over, which is its own base section - not the stable depth read
        // at the tip. The 2D reference the anchor's motion is fitted to has the cantilever's root exactly that
        // deep, on a body taken as unbounded below, so the body's own thickness never enters. Using the
        // tip's stable depth made the rotation depend on how much part happened to lie under the point being
        // analysed: on a uniform bar, two points at different heights got 3.00 and 6.12 for a region that is
        // identical in both cases.
        var midThickness = hBase;
        double anchorRotation = -GetAnchorRotation(settings.ProcessParameters, midLength, midThickness)*MidFactor(ray)*settings.MidDeformationScale; //negative rotation = tip goes up
        double localTipForce = -6* I_eff * anchorRotation / (lever * lever) ;
        double localTipMomentFromAnchor = -2 * I_eff * anchorRotation / lever;
        localTipMoment += localTipMomentFromAnchor;
        // The anchor lifts as well as turns - see GetAnchorLift - and lifting the whole lever rigidly moves the tip
        // by (w, 0), held by K (w, 0).
        double anchorLift = GetAnchorLift(settings.ProcessParameters, midLength, midThickness) * MidFactor(ray) * settings.MidDeformationScale;
        localTipForce += a * anchorLift;
        localTipMoment += b * anchorLift;

        //rotate local load to global system
        globalLoad[0] += localTipForce;
        globalLoad[1] += -s * localTipMoment;
        globalLoad[2] += c * localTipMoment;
    }

    /// <summary>
    /// A cantilever whose depth follows the ray's sampled profile - free edge, the samples, the ray's end
    /// point at its ramp depth, and for a walked ray on from there to where the walk ended - instead of a
    /// straight taper between edge and end.
    ///
    /// The tip stiffness comes from the flexibility of that profile: with s running from the tip and E = 1,
    /// deflection per tip force is the integral of s^2/I, rotation per tip moment that of 1/I, and the cross
    /// term that of s/I, all over the lever. Inverting that 2x2 is exact for any profile; for a prismatic beam
    /// it is 12I/L^3, 6I/L^2, 4I/L. The anchor's motion enters through the same stiffness: turning the whole
    /// lever rigidly moves the tip by (-theta L, theta) with no internal force, so holding the tip against it
    /// takes K (-theta L, theta), and lifting it by w takes K (w, 0). The shrinkage moment comes from the same profile - see ShrinkageTipMoment.
    /// Torsion keeps the single-depth form, on the depth that gives the same tip deflection per tip force.
    /// </summary>
    private void AddProfiledCantilever(FactorizedMidRayRep ray, StabilityAnalysisSettings settings, double lDown,
        double edgeBehind, double measuredAnchor, double rampDepth, double[] globalStiffness, double[] globalLoad)
    {
        var process = settings.ProcessParameters;
        double hTip = process.PowderMeltPoolDepth;

        // Samples at the same distance - a cliff, every level from the shallow one down entered at once - come
        // deepest first, so the profile steps straight to the deepest of them.
        // Distance and depth along the lever, which runs from the free edge - depth 0, the melt pool alone -
        // and so starts edgeBehind before the analysis point the ray and its samples are measured from. On a
        // straight wall the samples then lie on the straight line from the edge to the end point exactly: the
        // depth already under the analysis point is simply the line's depth there. Measured from the analysis
        // point instead, with depth 0 put there, they sat 0.04-0.08mm above the line on a straight 20 degree
        // finger and stiffened every straight wall.
        double lever = lDown + edgeBehind;
        var profile = new List<(double s, double depth)> { (0.0, 0.0) };
        foreach (var (distance, depth) in ray.TaperSamples!)
        {
            var last = profile[^1];
            if (edgeBehind + distance > last.s && distance < measuredAnchor && depth > last.depth && depth < rampDepth)
                profile.Add((edgeBehind + distance, depth));
        }
        // Where the ramp ends in a cliff, its last level was crossed before the anchor, and the depth at the anchor
        // lies between that level and the next one, which the ray only reached at the cliff itself - see
        // MidRayRep.RampNextDepth. The probe sees nothing in between, so taking the level made every such anchor up
        // to one level too shallow - 1.32 instead of 1.54mm on a 20 degree finger - and the anchor's rotation and
        // lift grow as that depth shrinks. The ramp's own slope, carried on to the anchor, finds the depth, held
        // inside that bracket.
        double anchorDepth = rampDepth;
        double nextDepth = Math.Min(ray.RampNextDepth, ray.MaxDepth);
        if (rampDepth == ray.RampEndDepth && nextDepth > rampDepth && profile.Count >= 2)
        {
            var (s0, d0) = profile[^2];
            var (s1, d1) = profile[^1];
            if (s1 > s0 && d1 > d0)
                anchorDepth = Math.Clamp(d1 + (d1 - d0) / (s1 - s0) * (edgeBehind + measuredAnchor - s1), rampDepth, nextDepth);
        }
        profile.Add((edgeBehind + measuredAnchor, anchorDepth));
        if (ray.TiltedWallDepth > anchorDepth && ray.TiltedWallLeverLength > measuredAnchor)
            profile.Add((edgeBehind + ray.TiltedWallLeverLength, ray.TiltedWallDepth));

        // The same profile as section depths over the lever: cut at the lever, or held at the ramp depth
        // beyond the end point where the lever is floored past it.
        var nodes = new List<(double s, double h)>();
        for (int k = 0; k < profile.Count && profile[k].s < lever; k++)
            nodes.Add((profile[k].s, hTip + profile[k].depth));
        nodes.Add((lever, hTip + DepthAlong(profile, lever)));

        // One equivalent depth for every stiffness term, as for a straight taper: the one a prismatic beam
        // needs for the same tip deflection under a tip force, the integral of s^2/I. On a straight taper
        // that is exactly TaperedEquivalentDepth, so only a profile that really bends away from the straight
        // line changes anything. Inverting the full flexibility instead would be exact per term, but the
        // rotation terms are dominated by the thin tip and come out about three times softer on every
        // strongly tapered ray - knees and solid cone included - which the rest of the model is not built for.
        var flex = ProfileFlexibility(nodes);
        double hBend = Math.Cbrt(4.0 * lever * lever * lever / flex.Fss);
        double I_eff = hBend * hBend * hBend / 12;
        double a = 12 * I_eff / (lever * lever * lever);
        double b = 6 * I_eff / (lever * lever);
        double d = 4 * I_eff / lever;
        double g = RectTorsionConstant(hBend, hTip) / (2.0 * (1.0 + 0.3) * lever);

        double hBase = nodes[^1].h;
        double m_eff = ShrinkageTipMoment(nodes, process, I_eff, lever) * DownMiddleFactor(ray, settings);

        double midLength = ray.ClosestContourIntersection - lDown;
        double anchorRotation = -GetAnchorRotation(process, midLength, hBase) * MidFactor(ray) * settings.MidDeformationScale;
        double localTipForce = -6 * I_eff * anchorRotation / (lever * lever);
        double localTipMoment = -m_eff - 2 * I_eff * anchorRotation / lever;
        double anchorLift = GetAnchorLift(process, midLength, hBase) * MidFactor(ray) * settings.MidDeformationScale;
        localTipForce += a * anchorLift;
        localTipMoment += b * anchorLift;

        double c = Math.Cos(ray.Orientation);
        double s = Math.Sin(ray.Orientation);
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

    // The share of its shrinkage moment a cantilever keeps where the top layer around its middle reaches further
    // to the tip's side than to the anchor's - see FactorizedMidRayRep.FactorizationDownMiddle.
    // The shares a cantilever keeps of what the mid region and its own overhang drive - see
    // FactorizedMidRayRep.FactorizationAtMid and FactorizationDownMiddle.
    private static double MidFactor(FactorizedMidRayRep ray) => ray.FactorizationAtMid;

    private static double DownMiddleFactor(FactorizedMidRayRep ray, StabilityAnalysisSettings settings) =>
        settings.FactorizeShrinkageAtCantileverMiddle ? ray.FactorizationDownMiddle : 1.0;

    private static double DepthAlong(List<(double s, double depth)> profile, double at)
    {
        for (int k = 1; k < profile.Count; k++)
        {
            if (at <= profile[k].s)
            {
                var (s0, d0) = profile[k - 1];
                var (s1, d1) = profile[k];
                return d0 + (d1 - d0) * (at - s0) / (s1 - s0);
            }
        }
        return profile[^1].depth;
    }

    /// <summary>Flexibility integrals of a cantilever over a piecewise linear depth profile, E = 1, I = h^3/12.</summary>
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
    /// The tip moment that bends a cantilever of stiffness i (E = 1) and span lever as far as the shrinking sheet
    /// curls it free - see FreeCurlDeflection. Under a tip moment a beam deflects M L^2 / 2I, so M = 2 I w0 / L^2.
    ///
    /// A pure moment, rather than the tip force and moment that would also reproduce the free tip's rotation: the
    /// rays of a point all share its rotation, and two opposite rays whose curvature lies near their tips - every
    /// taper from the melt pool - then hold each other into a negative deflection. Along the arc of a dome, where a
    /// straight ray only deepens because the arc curves away from it, that turned the curved overhangs negative.
    /// </summary>
    private static double ShrinkageTipMoment(IReadOnlyList<(double s, double h)> nodes, ProcessParameters process, double i, double lever) =>
        2 * i * FreeCurlDeflection(nodes, process.SolidMeltPoolDepths, process.totalShrinkage) / (lever * lever);

    /// <summary>
    /// How far the tip of a free cantilever curls when the sheet re-solidifying on top of it shrinks, E = 1: every
    /// section of depth h bends by kappa = 6 eps ts (h - ts) / h^3, and the tip moves w0 = int kappa s ds. That is
    /// the sheet's force eps ts acting at its eccentricity (h - ts) / 2 from the neutral axis, over h^3 / 12; a
    /// section no deeper than the sheet has no eccentricity and does not curl. ts is SolidMeltPoolDepths, not the
    /// powder layer thickness - re-scanning a layer with no new powder adds no thickness and still curls the part.
    ///
    /// The thin tip curls most, so the profile matters. One moment taken from the profile's mean depth, as before,
    /// curled every taper from the melt pool only 0.68 times as far as this integral; a 2D plane-stress FE section
    /// of the same profile agrees with the integral to within 3%. On a prismatic beam the two are the same.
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
            double length = s1 - s0;

            if (Math.Abs(h1 - h0) < NearlyUniformSegment * Math.Min(h0, h1))
            {
                // Nearly prismatic: as in ProfileFlexibility, five Gauss points where the closed form cancels.
                for (int q = 0; q < GaussNodes.Length; q++)
                {
                    double t = 0.5 * (1 + GaussNodes[q]);
                    double sq = s0 + t * length, hq = h0 + t * (h1 - h0);
                    w += 0.5 * GaussWeights[q] * length * (hq - ts) / (hq * hq * hq) * sq;
                }
                continue;
            }

            // h = alpha + beta s; (h - ts) s / h^3 ds integrates in u = h to (ln u + (ts + alpha) / u - ts alpha / 2u^2) / beta^2.
            double beta = (h1 - h0) / length;
            double alpha = h0 - beta * s0;
            w += (Math.Log(h1 / h0) + (ts + alpha) * (1 / h1 - 1 / h0) - 0.5 * ts * alpha * (1 / (h1 * h1) - 1 / (h0 * h0))) / (beta * beta);
        }
        return 6 * eps * ts * w;
    }

    private const double NearlyUniformSegment = 0.05;
    private static readonly double[] GaussNodes = { -0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831, 0.9061798459386640 };
    private static readonly double[] GaussWeights = { 0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891 };

    /// <summary>
    /// Equivalent uniform depth of a linearly tapered cantilever: the depth a prismatic beam would need to
    /// reproduce the exact tip deflection of the tapered one. Bending compliance integrates (L-x)^2/h(x)^3,
    /// so it is dominated by the root, and simply averaging the two end depths under-predicts the stiffness
    /// by 30-40% at the tapers seen here.
    /// </summary>
    private static double TaperedEquivalentDepth(double hBase, double hTip)
    {
        double r = hTip / hBase;
        double d = r - 1.0;
        // J -> 1/3 as the taper vanishes, where the closed form is 0/0; fall back to its series there.
        double J = Math.Abs(d) < 1e-3
            ? 1.0 / 3.0 - 0.25 * d
            : (1.5 + Math.Log(r) + 0.5 * r * r - 2.0 * r) / (d * d * d);
        return hBase / Math.Cbrt(3.0 * J);
    }

    static double RectTorsionConstant(double h, double t = 1.0)
    {
        double aSide = Math.Max(h, t), bSide = Math.Min(h, t);
        return aSide * bSide * bSide * bSide *
               (1.0 / 3.0 - 0.21 * (bSide / aSide) * (1.0 - Math.Pow(bSide, 4) / (12.0 * Math.Pow(aSide, 4))));
    }


    // How the mid region moves the cantilever's root as the sheet on it shrinks: it turns by GetAnchorRotation and
    // lifts by GetAnchorLift, and beyond about a millimetre from the root the cantilever follows as a rigid body.
    // Measured in the 2D sections of SectionReferenceSet - sheet only on the mid region - the share of the edge's
    // deflection this causes is w + theta L to within 0.2% on every finger root, whatever the overhang angle.
    //
    // Fitted to a 2D plane-stress block that stands in for any mid region: span wide with its far face free, 10mm
    // deep and fixed underneath, the sheet SolidMeltPoolDepths deep shrinking over its whole top. On its near face an
    // elastic arm as deep as the cantilever's root (midHeight) and four times as long, carrying no sheet: w and theta
    // are its rigid motion. The arm is the cantilever's own root holding the face; a face held perfectly flat instead
    // turns 6-18% too little and lifts up to 63% too little against the fingers, a free face turns far too much. The
    // block with the arm gives the fingers' rotation to within 0-12% and their lift to within 6%.
    //
    //  - the rotation goes as 1/midHeight and saturates with span on the scale of midHeight: once the span is a few
    //    times the root depth, more mid region adds nothing.
    //  - the lift grows with the logarithm of span/midHeight and is nothing once the span is shorter than the root
    //    is deep. On a short lever it is most of the anchor's share: a third to two thirds of it a quarter of a
    //    millimetre into a finger.
    //
    // Fitted over midHeight 0.4..4mm and spans 0.3..40mm, the rotation to within 15% wherever it is not near zero,
    // the lift to within 0.3um up to 20mm of span. Both are linear in the sheet's depth and strain.
    private const double AnchorRotationScale = 4.4933;
    private const double AnchorRotationSpanFactor = 1.6533;
    private const double AnchorRotationSpanExponent = 1.3732;
    private const double AnchorLiftScale = 1.1332;

    private double GetAnchorRotation(ProcessParameters process, double midlengths, double midHeight)
    {
        double span = Math.Max(midlengths, 0.0);
        double saturation = 1.0 - Math.Exp(-Math.Pow(span / (AnchorRotationSpanFactor * midHeight), AnchorRotationSpanExponent));
        return AnchorRotationScale * process.totalShrinkage * process.SolidMeltPoolDepths / midHeight * saturation;
    }

    private static double GetAnchorLift(ProcessParameters process, double midlengths, double midHeight) =>
        AnchorLiftScale * process.totalShrinkage * process.SolidMeltPoolDepths * Math.Log(Math.Max(midlengths / midHeight, 1.0));

    #endregion


}