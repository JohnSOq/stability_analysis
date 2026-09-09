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

public class RankedRayCastResult
{
    public List<MidRayRep> Rays;
    public Point64 rayCastOrigin;
    public double StableDepth;

    public RankedRayCastResult(List<MidRayRep> rays, Point64 rayCastOrigin, double stableDepth)
    {
        Rays = rays;
        this.rayCastOrigin = rayCastOrigin;
        StableDepth = stableDepth;
    }
}





