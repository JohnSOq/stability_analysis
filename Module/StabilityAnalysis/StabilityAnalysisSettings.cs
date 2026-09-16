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
    /// Free length of the outer cantilever, in mm. The alternative - letting each ray run until it reaches a
    /// fixed probe depth - makes the free length scale as 1/tan(overhang), and that forces the deflection to
    /// scale as its square: two overhangs sampled down to the same depth have identical section profiles and
    /// differ only by a uniform stretch of the whole chain, so their deflections are locked at that stretch
    /// squared however the taper is modelled. Every depth band then carries the same ratio, which is why
    /// deepening the probe never moved it. Capping by length instead lets two overhangs reach different
    /// depths over the same span, so the angle enters through how fast the section thickens rather than
    /// through the span alone.
    ///
    /// Calibration value, not a measured one. 6.0 sits on a plateau of the tool's own response: it puts the
    /// 16/28 degree deflection ratio at 2.07 against an FE-derived 2.0, and anything from 4 to 6 lands
    /// between 1.99 and 2.07, so the exact figure matters little. Below that the curve steepens (1.71 at
    /// 1.5mm); above it the lever stops binding, the contour distance takes over and the ratio climbs back
    /// toward 3.1. Calibrated on two overhang angles only - a third would be the real test.
    /// </summary>
    public double CantileverLeverLengthMm;

    public StabilityAnalysisSettings(double midDeformationScale, ProcessParameters processParameters,
        double cantileverLeverLengthMm = 6.0)
    {
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        CantileverLeverLengthMm = cantileverLeverLengthMm;
    }
}





