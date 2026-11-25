namespace StabilityAnalysis;

public sealed class PolylineLayer
{
    public double Height { get; init; }
    public IReadOnlyList<Polyline2D> Polylines { get; init; } = Array.Empty<Polyline2D>();
}
