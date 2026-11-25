using Clipper2ZLib;

namespace StabilityAnalysis;

public class PointResult
{
    public PointResult(Point2D center, PointValues stability, int regionIndex, int pointIndex)
    {
        Center = center;
        Stability = stability;
        RegionIndex = regionIndex;
        PointIndex = pointIndex;
    }
    public Point2D Center { get; }
    public PointValues Stability { get; }
    public int RegionIndex;
    public int PointIndex;

    /// <summary>The contour's inward normal at the point, unit length - which way the surface there faces.</summary>
    public Point2D InwardNormal { get; init; }

    /// <summary>A point of a region not joined to the build plate: flagged unsupported, -1 in place of a
    /// deflection.</summary>
    internal static PointResult Unsupported(Point64 contourPoint, Point64 inwardNormal, int regionIndex, int pointIndex)
    {
        Point2D center = new Point2D() { X = contourPoint.X * StabilityAnalyser.MmPerClipperUnit, Y = contourPoint.Y * StabilityAnalyser.MmPerClipperUnit };
        return new PointResult(center, new PointValues(0, 0, 0, -1, 0, false, false, true), regionIndex, pointIndex)
            { InwardNormal = UnitNormal(inwardNormal) };
    }

    /// <summary>A contour point's result: where it is, its deflection, and the distance to its nearest anchor.</summary>
    internal static PointResult At(Point64 contourPoint, Point64 inwardNormal, double deflection, double distanceToAnchor, int regionIndex,
        int pointIndex, bool fullyStable = false)
    {
        Point2D center = new Point2D() { X = contourPoint.X * StabilityAnalyser.MmPerClipperUnit, Y = contourPoint.Y * StabilityAnalyser.MmPerClipperUnit };

        PointValues stabilityValues = new PointValues(distanceToAnchor, 0, 0, deflection, 0, fullyStable, false, false);
        return new PointResult(center, stabilityValues,regionIndex,pointIndex) { InwardNormal = UnitNormal(inwardNormal) };
    }

    private static Point2D UnitNormal(Point64 normal)
    {
        double length = Math.Sqrt((double)normal.X * normal.X + (double)normal.Y * normal.Y);
        return length > 0 ? new Point2D(normal.X / length, normal.Y / length) : new Point2D(0, 0);
    }
}
