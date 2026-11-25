using Clipper2ZLib;

namespace StabilityAnalysis;

public class PointCantilevers
{
    public List<Cantilever> Rays;
    public Point64 AnalysisPoint;
    public double DeepestBeforeLayerExit;

    public PointCantilevers(List<Cantilever> rays, Point64 analysisPoint, double deepestBeforeLayerExit)
    {
        Rays = rays;
        AnalysisPoint = analysisPoint;
        DeepestBeforeLayerExit = deepestBeforeLayerExit;
    }
}





