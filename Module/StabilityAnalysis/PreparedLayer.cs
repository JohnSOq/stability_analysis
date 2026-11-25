using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>
/// What a layer's analysis needs from the layer alone, before the map is read: per region its contour points,
/// which of them are fully stable, and the analysis points of the rest; and the edge grid of every region with
/// points to analyse, for the layer probe.
/// </summary>
internal sealed class PreparedLayer
{
    public readonly List<RegionPoints> PerRegion = new();
    public readonly Dictionary<int, EdgeGrid> RegionGrids = new();
}
