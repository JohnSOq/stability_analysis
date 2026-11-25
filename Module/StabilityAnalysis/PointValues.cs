namespace StabilityAnalysis;

/// <summary>What the analysis reports for a contour point - the values of its row in wholeJob.csv.</summary>
public class PointValues
{
    public PointValues(double distanceToAnchor, double deflection, bool fullyStablePoint, bool tooThin, bool unsupported)
    {
        DistanceToAnchor = distanceToAnchor;
        Deflection = deflection;
        FullyStablePoint = fullyStablePoint;
        TooThin = tooThin;
        Unsupported = unsupported;
    }

    /// <summary>The nearest anchor of the point's cantilevers, mm; NaN where it has none.</summary>
    public double DistanceToAnchor { get; }

    /// <summary>How far the point rises, mm: -1 where its region is unsupported, NaN where it is not evaluated.</summary>
    public double Deflection { get; }

    public bool FullyStablePoint { get; }
    public bool TooThin { get; }
    public bool Unsupported { get; }
}
