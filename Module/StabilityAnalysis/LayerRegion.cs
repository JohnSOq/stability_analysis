using Clipper2ZLib;

namespace StabilityAnalysis;

public class LayerRegion
{
    public Paths64 ContourAndHoles;
    public int Index;

    public LayerRegion(Paths64 contourAndHoles, int index)
    {
        ContourAndHoles = contourAndHoles;
        Index = index;
    }

    /// <summary>
    /// The layer's regions: each positive path with the holes it holds, in the order of the paths. A hole belongs to
    /// the smallest contour holding it - with a ring inside the hole of another, the inner ring's hole lies in both
    /// contours but is the inner ring's - whichever of them comes first in the layer.
    /// </summary>
    public static List<LayerRegion> Of(Paths64 layerPaths)
    {
        List<LayerRegion> regions = new List<LayerRegion>();
        var holes = new List<Path64>();
        for (int i = 0; i < layerPaths.Count; i++)
            if (Clipper.IsPositive(layerPaths[i]))
                regions.Add(new LayerRegion(new Paths64() { layerPaths[i] }, i));
            else
                holes.Add(layerPaths[i]);
        if (holes.Count == 0)
            return regions;

        var bounds = new Rect64[regions.Count];
        var area = new double[regions.Count];
        for (int r = 0; r < regions.Count; r++)
        {
            bounds[r] = Clipper.GetBounds(regions[r].ContourAndHoles[0]);
            area[r] = Math.Abs(Clipper.Area(regions[r].ContourAndHoles[0]));
        }
        foreach (var hole in holes)
        {
            var p = hole[0];
            int inside = -1;
            for (int r = 0; r < regions.Count; r++)
                if ((inside < 0 || area[r] < area[inside])
                    && p.X >= bounds[r].left && p.X <= bounds[r].right && p.Y >= bounds[r].top && p.Y <= bounds[r].bottom
                    && Clipper.PointInPolygon(p, regions[r].ContourAndHoles[0]) != PointInPolygonResult.IsOutside)
                    inside = r;
            if (inside >= 0)
                regions[inside].ContourAndHoles.Add(hole);
        }
        return regions;
    }
}
