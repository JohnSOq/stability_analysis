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

public class SingleLayerRayCastResult
{
    public List<(double, double)> Orientation2ClosesContourIntersection;

    public SingleLayerRayCastResult(List<(double, double)> orientation2ClosesContourIntersection)
    {
        Orientation2ClosesContourIntersection = orientation2ClosesContourIntersection;
    }
}





