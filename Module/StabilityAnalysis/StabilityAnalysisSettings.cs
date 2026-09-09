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

    public StabilityAnalysisSettings(int maxRank, double midDeformationScale, ProcessParameters processParameters, bool onlyUseMidConnectedRays)
    {
        MaxRank = maxRank;
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        OnlyUseMidConnectedRays = onlyUseMidConnectedRays;
    }
}





