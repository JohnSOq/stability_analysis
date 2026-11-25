namespace StabilityAnalysis;

public class LayerResult
{
    public LayerResult(List<PointResult> points)
    {
        Points = points;
    }
    public List<PointResult> Points { get; }
}
