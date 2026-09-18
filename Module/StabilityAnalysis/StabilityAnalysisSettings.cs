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
    /// Paired with AnchorProbeDepthMm: a ray reaches the probe depth at probeDepth/tan(overhang), so setting
    /// the cap equal to the probe depth makes it bind at exactly 45 degrees. Everything shallower than that -
    /// which is everything still analysed, since FullyStableWallAngleDeg resolves 45 degrees and above as
    /// self-supporting - gets the full lever, while locally well-anchored rays keep their short one.
    ///
    /// Calibration value, not a measured one. 6.0 sits on a plateau of the tool's own response: it puts the
    /// 16/28 degree deflection ratio at 2.07 against an FE-derived 2.0, and anything from 4 to 6 lands
    /// between 1.99 and 2.07, so the exact figure matters little. Below that the curve steepens (1.71 at
    /// 1.5mm); above it the lever stops binding, the contour distance takes over and the ratio climbs back
    /// toward 3.1. Calibrated on two overhang angles only - a third would be the real test.
    /// </summary>
    public double CantileverLeverLengthMm;

    /// <summary>
    /// Vertical spacing between analysed layers, in mm. Only every nth slice is analysed, n chosen so the
    /// step lands closest to this height, so it trades run time against how finely the result field is
    /// sampled up the build. It does not change any analysed value - only which layers get one.
    /// </summary>
    public double AnalysisLayerHeightMm = 0.1;

    /// <summary>
    /// How deep below the top layer the depth bucket is built, in mm. This is what a ray walks down to find
    /// its anchor, so it bounds every reported StableDepth and therefore the section depth the cantilever
    /// model sees. Note it no longer sets the cantilever's free length - see CantileverLeverLengthMm - but it
    /// still caps the taper slope a ray can measure, and deepening it costs a Clipper intersection per extra
    /// bucket entry on every analysed layer.
    /// </summary>
    public double AnchorProbeDepthMm = 6.0;

    /// <summary>Number of directions in each ray fan. Also the resolution of the shrinkage factorisation.</summary>
    public int RayCount = 40;

    /// <summary>
    /// Ray casts are capped at this length, in mm. The model deliberately looks at LOCAL support only - it is
    /// a stability index, not an FE deformation solve - so material further away is not expected to influence
    /// a point. Shortening it was evaluated as a performance measure and rejected: with the clip region
    /// pre-processed once per batch it is only worth ~1.35x even on the heaviest layer, while a 50mm cap
    /// perturbed results by up to 0.05 - half the 0.1 deformation threshold decisions are made on - and
    /// flipped a handful of points, always from unstable to stable.
    /// </summary>
    public double MaxRayLengthMm = 50.0;

    public StabilityAnalysisSettings(double midDeformationScale, ProcessParameters processParameters,
        double cantileverLeverLengthMm = 6.0)
    {
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        CantileverLeverLengthMm = cantileverLeverLengthMm;
    }
}





