namespace StabilityAnalysis;

public class PointValues
{
    public PointValues(double distanceToAnchor, double distanceToContour, int originRank, double zDeformation, double inwardDistanceToAnchor, bool fullyStablePoint, bool tooThin, bool unsupported)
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
}
