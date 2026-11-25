using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>Where a contour point is analysed from, and the index of that contour point in its region.</summary>
internal readonly record struct AnalysisPoint(Point64 Point, int ContourIndex);
