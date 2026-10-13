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

/// <summary>How the rays of the stability analysis are cast.</summary>
public enum StabilityAnalysisType
{
    /// <summary>Clipped against the polygons of each layer's depth ladder - see PolygonRayCaster.</summary>
    Polygon,

    /// <summary>
    /// Cast on a grid depth map, every boundary that decides a result taken from the layers' own contours -
    /// see GridRayCaster. Reproduces Polygon, several times faster on large parts. The layers are analysed one
    /// after another, each with its points in parallel.
    /// </summary>
    DepthGrid
}

/// <summary>Whether the anchor path distance takes part - see AnchorPathField.</summary>
public enum AnchorPathMode
{
    /// <summary>Not computed.</summary>
    Off,

    /// <summary>
    /// Computed, and every analysed point records which of its rays would switch to an anchor path - see
    /// SegmentStability.AnchorPathDryRun - but no result changes. Depth grid only.
    /// </summary>
    DryRun,

    /// <summary>
    /// Rays switch to their anchor path where it is shorter - see ParallelStabilityAnalyser.FindAnchorPathSwitches
    /// - and every ray reaching probe depth, by any of the three ways, joins the spider. Depth grid only.
    /// </summary>
    SwitchRays
}

/// <summary>Where a cantilever ray's depth profile between tip and anchor is sampled - see PolygonRayCaster.SampleDepthProfiles.</summary>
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

    /// <summary>Number of directions in each ray fan. Also the resolution of the shrinkage factorization.</summary>
    public int RayCount = 40;

    /// <summary>
    /// Ray casts are capped at this length, in mm. The model deliberately looks at LOCAL support only - it is
    /// a stability index, not an FE deformation solve - so material further away is not expected to influence
    /// a point. Shortening it was evaluated as a performance measure and rejected: with the clip region
    /// pre-processed once per batch it is only worth ~1.35x even on the heaviest layer, while a 50mm cap
    /// perturbed results by up to 0.05 - half the 0.1 deformation threshold decisions are made on - and
    /// flipped a handful of points, always from unstable to stable.
    /// </summary>
    public double MaxRayLengthMm;

    /// <summary>How the rays are cast - see StabilityAnalysisType.</summary>
    public StabilityAnalysisType AnalysisType;

    /// <summary>Cell size of the depth map, in mm, for StabilityAnalysisType.DepthGrid.</summary>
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
    /// A ray switches to an anchor path only where that path - out to a depth maximum of the ray, then the anchor
    /// path distance from there - is shorter than the ray's own classic anchor by at least this share of it.
    /// </summary>
    public double AnchorPathSwitchMargin = 0.1;

    /// <summary>
    /// A ray's depth maximum only counts as a place to switch from with at least this many melt-pool lips
    /// (ProcessParameters.PowderMeltPoolDepth) of material under it: a ray pointing back out of the part has its
    /// maximum right at its start, over the melt pool alone.
    /// </summary>
    public double AnchorPathMinDepthLips = 3;

    /// <summary>
    /// Experimental, the nearest-anchor rule: a ray switches only if its path is also shorter, by AnchorPathSwitchMargin, than the nearest
    /// classic anchor of any ray of its point. Keeps the oblique rays of a narrow finger, which leave it sideways,
    /// from switching where the straight-on ray reaches probe depth classically; but it also stops a path over a
    /// support under one overhang wherever another direction has a short classic anchor.
    /// TO CHECK where results look off near supports reached at an angle: run with this off. Without it the 2D set
    /// goes from 5.6% to 8.0%, from the oblique finger rays - their contour bound reaches the finger's tip corner,
    /// past where they leave the finger sideways - while the 16mm and solid cones improve, FE 11.2% to 9.3%.
    /// </summary>
    public bool AnchorPathMustBeatNearestAnchor = true;

    /// <summary>
    /// Where a switched cantilever's curl ends - its cap node - between its switch point (0) and its contour bound
    /// (1). Made up, not fitted: the switch point alone curls too little, the contour bound, which on an oblique ray
    /// reaches the tip corner past where the ray leaves the part, too much.
    /// </summary>
    public double AnchorPathCurlReach = 0.5;

    /// <summary>Cell size of the anchor path field, in mm - see AnchorPathField.</summary>
    public double AnchorPathCellMm = 0.5;

    public StabilityAnalysisSettings(double midDeformationScale, ProcessParameters processParameters,
        double anchorDistanceCapMm, double analysisLayerHeightMm, double probeWindowMm, double maxRayLengthMm,
        StabilityAnalysisType analysisType = StabilityAnalysisType.Polygon)
    {
        AnalysisType = analysisType;
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        AnchorDistanceCapMm = anchorDistanceCapMm;
        AnalysisLayerHeightMm = analysisLayerHeightMm;
        ProbeWindowMm = probeWindowMm;
        MaxRayLengthMm = maxRayLengthMm;
    }
}





