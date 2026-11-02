using Clipper2ZLib;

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





