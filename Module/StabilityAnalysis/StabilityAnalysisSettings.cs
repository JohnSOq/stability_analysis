using Clipper2ZLib;
using StabilityAnalysis;
using System;
using System.Collections.Generic;
using System.Collections.Specialized;
using System.ComponentModel.DataAnnotations;
using System.ComponentModel.Design;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Threading.Tasks;

/// <summary>Whether the anchor path distance takes part - see AnchorPathField.</summary>
public enum AnchorPathMode
{
    /// <summary>Not computed.</summary>
    Off,

    /// <summary>
    /// Computed, and every analysed point records which of its rays would switch to an anchor path - see
    /// SegmentStability.AnchorPathDryRun - but no result changes.
    /// </summary>
    DryRun,

    /// <summary>
    /// A ray that does not reach probe depth itself is completed by its anchor path - see
    /// ParallelStabilityAnalyser.FindAnchorPathSwitches - and stays in the spider where its cantilever is clearly
    /// stiffer than the stiffest direct one - see AnchorPathStiffnessMargin; every ray reaching probe depth joins the
    /// spider, switched to a support it crosses on the way where that is clearly stiffer than itself - see
    /// ParallelStabilityAnalyser.SwitchDirectRays.
    /// </summary>
    SwitchRays
}

/// <summary>Where a cantilever ray's depth profile between tip and anchor is sampled - see GridRayCaster.SampleDepthProfiles.</summary>
public enum DepthProfileResolution
{
    /// <summary>
    /// At every level of the depth ladder: the profile as finely as the ladder holds it. A few samples snap to
    /// the nearest level, and on an underside with a shelf in it a sample just above or just below the shelf's
    /// depth puts the shelf's whole length into the profile or none of it.
    /// </summary>
    EveryLevel,

    /// <summary>At the levels nearest a third and two thirds of the ray's ramp depth. Cheaper, kept for debugging.</summary>
    TwoSamples
}

public class StabilityAnalysisSettings
{
    public ProcessParameters ProcessParameters;
    public double MidDeformationScale;

    /// <summary>
    /// Merge each layer's paths into one correctly oriented set (a NonZero union) before anything else looks
    /// at them. Off by default - a slicer normally emits clean layers and the union costs a Clipper pass per
    /// layer. Turn it on for input whose outer contours overlap each other: untouched, every overlapping
    /// outer becomes its own LayerRegion, so the buried part of each boundary is sampled as though it were
    /// free surface and the rays inside one region stop at a wall that is not really there.
    /// </summary>
    public bool SanitizeLayerGeometry;

    /// <summary>
    /// Upper bound on the free length of the outer cantilever, in mm. A ray whose anchor is nearer than this
    /// keeps its own shorter length; the cap only ever shortens. Leaving the free length uncapped makes it
    /// scale as 1/tan(overhang), and that forces the deflection to
    /// scale as its square: two overhangs sampled down to the same depth have identical section profiles and
    /// differ only by a uniform stretch of the whole chain, so their deflections are locked at that stretch
    /// squared however the taper is modelled. Every depth band then carries the same ratio, which is why
    /// deepening the probe never moved it. Capping by length instead lets two overhangs reach different
    /// depths over the same span, so the angle enters through how fast the section thickens rather than
    /// through the span alone.
    ///
    /// Paired with ProbeWindowMm: a ray reaches the probe depth at probeDepth/tan(overhang), so setting
    /// the cap equal to the probe depth makes it bind at exactly 45 degrees. Everything shallower than that -
    /// which is everything still analysed, since FullyStableWallAngleDeg resolves 45 degrees and above as
    /// self-supporting - gets the full lever, while locally well-anchored rays keep their short one.
    ///
    /// Currently effectively off - both Program.cs and the correctness test pass 1000, so every ray keeps its
    /// own anchor distance. An earlier 6.0 was calibrated against two overhang angles; measured against the
    /// five angles and five widths in teststabilityanalysis_core it costs more than it buys. Going from 6.0
    /// to uncapped, as error against the FE ratios:
    ///
    ///   width 3mm vs 6mm    +40% -> +6%        15 degrees vs 20    -14% -> +7%
    ///   width 12mm vs 6mm   -23% -> -4%        30 degrees vs 20    +16% -> -9%
    ///
    /// So a flat cap was the main reason thin and medium fingers were wrong, not the anchor rotation. One
    /// thing gets worse uncapped: 10 degrees overshoots by +47%, which is the 1/tan(overhang) scaling above
    /// reasserting itself. The shallowest angles are where a cap is genuinely needed; it just should not bind
    /// on the rest, which is what a flat Math.Min cannot express.
    ///
    /// Not a reason either way, but measured here and worth recording: the same bar sampled at two heights.
    /// FE puts z=7mm at 2.06x z=2.7mm, and the model gives 1.02 capped, 1.17 uncapped - so both miss by about
    /// half and uncapping narrows the gap slightly. That one is not about the lever at all. On a tilted bar
    /// every layer overhangs, so tilt accumulates up the build and the tip integrates all of it; deflection
    /// comes out near-linear in height. The model anchors each point to a base it treats as rigid and has no
    /// term for an anchor that is itself displaced, which is the same gap that leaves the hollow cone
    /// backwards.
    /// </summary>
    public double AnchorDistanceCapMm;

    /// <summary>
    /// Vertical spacing between analysed layers, in mm. Only every nth slice is analysed, n chosen so the
    /// step lands closest to this height, so it trades run time against how finely the result field is
    /// sampled up the build. It does not change any analysed value - only which layers get one.
    /// </summary>
    public double AnalysisLayerHeightMm;

    /// <summary>
    /// How deep below the top layer the depth ladder is built, in mm. This is what a ray walks down to find
    /// its anchor, so it bounds every reported StableDepth and therefore the section depth the cantilever
    /// model sees. Note it no longer sets the cantilever's free length - see AnchorDistanceCapMm - but it
    /// still caps the taper slope a ray can measure, and deepening it costs a Clipper intersection per extra
    /// ladder entry on every analysed layer.
    /// </summary>
    public double ProbeWindowMm;

    /// <summary>Number of directions in each ray fan's sectors. Also the resolution of the shrinkage factorization.</summary>
    public int RayCount = 40;

    /// <summary>
    /// The fine fan: rays per sector of the RayCount fan, each a cantilever of its own, sharing the sector's
    /// factorization - see ParallelStabilityAnalyser.FactorizeSharedPerSector. A support 1mm wide 10mm out is crossed
    /// by two or three of them instead of at most one; the factorization, which grows with the square of the ray count,
    /// stays at RayCount. 1, off: with 4, rays a few degrees apart through the same 2D section counted it several
    /// times - the 30 degree knees of the 2D set read 13-15% low - and GMPPU took twice as long.
    /// </summary>
    public int FineFanRaysPerSector = 1;

    /// <summary>
    /// Candidate rays on either side of each ray that look for supports for it to switch to. They only read the depth
    /// along them for its maxima: where one crosses a support, the ray evaluates a switch candidate at that distance
    /// along itself - see GridRayCaster.SectorSupportDistances. With 2 the sector's 5 rays are 1.8 degrees apart,
    /// 0.31mm at 10mm and 0.63mm at 20mm, and a pin 1mm wide is crossed out to about 30mm, where the rays alone, 9
    /// degrees apart, miss most of them. 0 is off.
    /// </summary>
    public int SwitchCandidateRaysEachSide = 2;

    /// <summary>
    /// Which switches a point takes: the combination of them - each completed ray in or out, each direct ray on its
    /// connection or its best switch - that leaves the point's deflection lowest, instead of each switch on its own
    /// tip stiffness against AnchorPathStiffnessMargin. Two connections that are weak each, to supports on either side,
    /// hold the point's tilt together and are taken together - see ParallelStabilityAnalyser.SwitchesByDeflection.
    /// </summary>
    public bool SwitchesByDeflection = true;

    /// <summary>Cell size of the depth map the rays are cast on, in mm - see GridRayCaster.</summary>
    public double DepthGridCellMm = 0.05;

    /// <summary>How finely each cantilever's depth profile is sampled - see DepthProfileResolution.</summary>
    public DepthProfileResolution DepthProfile = DepthProfileResolution.EveryLevel;

    /// <summary>
    /// Whether each cantilever's shrinkage moment is scaled by FactorizedRay.OverhangFactor, the
    /// balance of top layer material around the middle of the cantilever.
    /// </summary>
    public bool UseOverhangFactor = true;

    /// <summary>Whether the anchor path distance takes part - see AnchorPathMode.</summary>
    public AnchorPathMode AnchorPath = AnchorPathMode.SwitchRays;

    /// <summary>
    /// A ray's depth maximum only counts as a place to switch from with at least this many melt-pool lips
    /// (ProcessParameters.PowderMeltPoolDepth) of material under it: a ray pointing back out of the part has its
    /// maximum right at its start, over the melt pool alone.
    /// </summary>
    public double AnchorPathMinDepthLips = 3;

    /// <summary>
    /// How much stiffer than the point's stiffest direct ray a switched ray has to be to stay in the spider - see
    /// ParallelStabilityAnalyser.KeepSwitchedStifferThanDirect. A completion that only leads back to the support a direct
    /// ray stands on - an oblique ray of a 2mm extrusion, back into the same wedge - comes out about as stiff as that
    /// ray while it carries far less load: it curls only to its exit and has no mid region. On a near tie it decided by
    /// a hair whether such copies joined, and with them the 2D set went from 5.5% to 15-18%. Chosen from the measured
    /// stiffness ratios, not fitted: the 2D copies lie below 1.1, while on GMPPU a quarter of the completions are at
    /// 1.5 or more.
    /// </summary>
    public double AnchorPathStiffnessMargin = 1.5;

    /// <summary>Cell size of the anchor path field, in mm - see AnchorPathField.</summary>
    public double AnchorPathCellMm = 0.5;

    public StabilityAnalysisSettings(double midDeformationScale, ProcessParameters processParameters,
        double anchorDistanceCapMm, double analysisLayerHeightMm, double probeWindowMm)
    {
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        AnchorDistanceCapMm = anchorDistanceCapMm;
        AnalysisLayerHeightMm = analysisLayerHeightMm;
        ProbeWindowMm = probeWindowMm;
    }
}





