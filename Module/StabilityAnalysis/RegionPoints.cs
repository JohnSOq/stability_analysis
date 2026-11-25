namespace StabilityAnalysis;

/// <summary>
/// One region of a layer as prepared for its analysis: its contour points, their results so far - the fully stable
/// ones resolved already - the analysis points of the rest, and which contour points are too thin to place one in.
/// </summary>
internal sealed record RegionPoints(LayerRegion Region, List<ContourPoint> ContourPoints, PointResult[] Values,
    List<AnalysisPoint> AnalysisPoints, bool[] TooThin);
