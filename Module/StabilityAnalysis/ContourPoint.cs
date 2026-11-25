using Clipper2ZLib;

namespace StabilityAnalysis;

/// <summary>A sample of the top layer's contour with its inward unit normal; an interior point has none.</summary>
internal readonly record struct ContourPoint(Point64 Point, Point64 InwardNormal);
