namespace StabilityAnalysis;

public class LayerStabilityAnalysisResult
{
    public LayerStabilityAnalysisResult(List<SegmentStability> stabilies)
    {
        Stabilies = stabilies;
    }
    public List<SegmentStability> Stabilies { get; }
}

public class SegmentStability
{
    public SegmentStability(Point2D center, StabilityValues stability)
    {
        Center = center;
        Stability = stability;
    }
    public Point2D Center { get; }
    public StabilityValues Stability { get; }
}

public class StabilityValues
{
    public StabilityValues(double distanceToAnchor, double distanceToContour, int originRank)
    {
        DistanceToAnchor = distanceToAnchor;
        DistanceToContour = distanceToContour;
        OriginRank = originRank;
    }
    public double DistanceToAnchor { get; }
    public double DistanceToContour { get; }
    public int OriginRank { get; }
}