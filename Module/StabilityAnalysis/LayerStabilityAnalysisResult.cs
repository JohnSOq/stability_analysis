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
    public SegmentStability(Point2D center, StabilityValues stability, int regionIndex, int pointIndex)
    {
        Center = center;
        Stability = stability;
        RegionIndex = regionIndex;
        PointIndex = pointIndex;
    }
    public Point2D Center { get; }
    public StabilityValues Stability { get; }
    public int RegionIndex;
    public int PointIndex;

    /// <summary>The contour's inward normal at the point, unit length - which way the surface there faces.</summary>
    public Point2D InwardNormal { get; init; }

    /// <summary>
    /// AnchorPathMode.DryRun only: the rays that would switch to an anchor path - their angle in degrees, where
    /// along the ray they would switch and how deep the material is there, the path's length - out to there plus
    /// the anchor path distance from there - and the ray's classic anchor distance (infinity where it does not reach probe depth). Empty where none
    /// would; null without a dry run.
    /// </summary>
    public List<(double angle, double at, double depth, double path, double classic)>? AnchorPathDryRun { get; set; }
}

public class StabilityValues
{
    public StabilityValues(double distanceToAnchor, double distanceToContour, int originRank, double zDeformation, double inwardDistanceToAnchor, bool fullyStablePoint, bool tooThin, bool unsupported)
    {
        DistanceToAnchor = distanceToAnchor;
        DistanceToContour = distanceToContour;
        OriginRank = originRank;
        ZDeformation = zDeformation;
        InwardDistanceToAnchor = inwardDistanceToAnchor;
        FullyStablePoint = fullyStablePoint;
        TooThin = tooThin;
        Unsupported = unsupported;
    }
    public double DistanceToAnchor { get; }
    public double InwardDistanceToAnchor { get; }
    public double DistanceToContour { get; }
    public int OriginRank { get; }
    public double ZDeformation { get; }
    public bool FullyStablePoint { get; }
    public bool TooThin { get; }
    public bool Unsupported { get; }
    public int StableRank;
}