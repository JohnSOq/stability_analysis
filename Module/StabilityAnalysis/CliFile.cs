namespace StabilityAnalysis;

public sealed class CliFile
{
    public IReadOnlyList<PolylineLayer> Layers { get; init; } = Array.Empty<PolylineLayer>();
}
