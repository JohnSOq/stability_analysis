namespace StabilityAnalysis;

public sealed class Polyline2D
{
    public int Id { get; init; }
    public int Direction { get; init; }
    public IReadOnlyList<Point2D> Points { get; init; } = Array.Empty<Point2D>();
}

public readonly record struct Point2D(double X, double Y);