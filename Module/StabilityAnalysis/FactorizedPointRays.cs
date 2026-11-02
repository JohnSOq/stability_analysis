using Clipper2ZLib;

public class FactorizedPointRays
{
    public List<FactorizedRay> Rays;
    public Point64 AnalysisPoint;
    public double StableDepth;
    public FactorizedPointRays(List<FactorizedRay> rays, Point64 analysisPoint, double stableDepth)
    {
        Rays = rays;
        AnalysisPoint = analysisPoint;
        StableDepth = stableDepth;
    }
}





