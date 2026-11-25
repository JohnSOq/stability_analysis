using Clipper2ZLib;

namespace StabilityAnalysis;

public class FactorizedPointCantilevers
{
    public List<FactorizedCantilever> Rays;
    public Point64 AnalysisPoint;
    public double DeepestBeforeLayerExit;
    public FactorizedPointCantilevers(List<FactorizedCantilever> rays, Point64 analysisPoint, double deepestBeforeLayerExit)
    {
        Rays = rays;
        AnalysisPoint = analysisPoint;
        DeepestBeforeLayerExit = deepestBeforeLayerExit;
    }
}





