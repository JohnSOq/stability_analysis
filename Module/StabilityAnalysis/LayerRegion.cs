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

public class LayerRegion
{
    public Paths64 ContourAndHoles;
    public int Index;

    public LayerRegion(Paths64 contourAndHoles, int index)
    {
        ContourAndHoles = contourAndHoles;
        Index = index;
    }

    public static List<LayerRegion> CreateConnectionRegions(Paths64 layerPaths)
    {
        List<LayerRegion> regions = new List<LayerRegion>();
        for (int i = 0; i < layerPaths.Count; i++)
        {
            Path64? path = layerPaths[i];
            if (Clipper.IsPositive(path))
            {
                regions.Add(new LayerRegion(new Paths64() { path } ,i));
            }
            else
            {
                //find the region this hole belongs to
                foreach (var region in regions)
                {
                    if (Clipper.PointInPolygon(path[0], region.ContourAndHoles[0]) != PointInPolygonResult.IsOutside)
                    {
                        region.ContourAndHoles.Add(path);
                        break;
                    }
                }
            }
        }
        return regions;
    }

}





