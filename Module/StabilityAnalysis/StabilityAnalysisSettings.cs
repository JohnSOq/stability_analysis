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
    public int MaxRank;
    public double MidDeformationScale;
    public bool OnlyUseMidConnectedRays;

    /// <summary>
    /// Merge each layer's paths into one correctly oriented set (a NonZero union) before anything else looks
    /// at them. Off by default - a slicer normally emits clean layers and the union costs a Clipper pass per
    /// layer. Turn it on for input whose outer contours overlap each other: untouched, every overlapping
    /// outer becomes its own LayerRegion, so the buried part of each boundary is sampled as though it were
    /// free surface and the rays inside one region stop at a wall that is not really there.
    /// </summary>
    public bool SanitizeLayerGeometry;

    public StabilityAnalysisSettings(int maxRank, double midDeformationScale, ProcessParameters processParameters, bool onlyUseMidConnectedRays)
    {
        MaxRank = maxRank;
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        OnlyUseMidConnectedRays = onlyUseMidConnectedRays;
    }
}





