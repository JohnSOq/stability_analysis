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

public class PointRays
{
    public List<Ray> Rays;
    public Point64 AnalysisPoint;
    public double StableDepth;

    public PointRays(List<Ray> rays, Point64 analysisPoint, double stableDepth)
    {
        Rays = rays;
        AnalysisPoint = analysisPoint;
        StableDepth = stableDepth;
    }
}





