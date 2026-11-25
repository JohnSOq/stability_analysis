using Clipper2ZLib;

namespace StabilityAnalysis;

public sealed partial class LayerProbe
{
    /// <summary>
    /// Every spider ray's shrinkage factors, from fans of rays cast on the region's edges: the balance of the top layer
    /// around the middles of the ray's overhang and anchor region - see CantileverGeometry.RegionFactor. The point's
    /// own fan gives the edge behind the point.
    /// </summary>
    /// <param name="contourPoints">Each result's contour point, the free edge its analysis point sits in from - see
    /// CantileverGeometry.RegionFactor.</param>
    public List<FactorizedPointCantilevers> Factorize(List<PointCantilevers> originalResults, LayerRegion region,
        int rayCount, IReadOnlyList<Point64> contourPoints)
    {
        var edgeGrid = EdgeGridOf(region);
        double maxUnits = RayBoundMm / _mmPerUnit;
        double angleStep = Math.PI * 2 / rayCount;
        var cos = new double[rayCount];
        var sin = new double[rayCount];
        for (int d = 0; d < rayCount; d++)
            (cos[d], sin[d]) = RayDirection(d * angleStep);

        List<(double, double)> ReachFan(double px, double py)
        {
            var orientation2Distance = new List<(double, double)>(rayCount);
            bool inside = edgeGrid.Inside(px, py);
            for (int d = 0; d < rayCount; d++)
                orientation2Distance.Add((d * angleStep, inside ? edgeGrid.FirstCrossing(px, py, cos[d], sin[d], maxUnits) * _mmPerUnit : 0));
            return orientation2Distance;
        }

        var results = new List<FactorizedPointCantilevers>(originalResults.Count);
        for (int k = 0; k < originalResults.Count; k++)
        {
            var original = originalResults[k];
            var origin = original.AnalysisPoint;
            var pointFan = ReachFan(origin.X, origin.Y);
            double nearestEdge = pointFan.Min(q => q.Item2);
            var factorized = new List<FactorizedCantilever>(original.Rays.Count);
            foreach (var ray in original.Rays)
            {
                int opposite = ((int)Math.Round(ray.Angle / angleStep) + rayCount / 2) % rayCount;
                double contourDistanceBeforeAnalysisPoint = Math.Min(pointFan[opposite].Item2, 2 * nearestEdge);
                var (normal, inset) = CantileverGeometry.InwardNormal(origin, contourPoints[k], ray.Angle, _mmPerUnit);
                var (overhangMiddle, anchorRegionMiddle, anchorRegionMiddleToBoundary) =
                    CantileverGeometry.RegionMiddles(ray, normal, inset, contourDistanceBeforeAnalysisPoint);
                // the middles where they are, not rounded to whole units
                double rx = Math.Cos(ray.Angle) / _mmPerUnit, ry = Math.Sin(ray.Angle) / _mmPerUnit;
                List<(double, double)> ReachFanAlong(double distance) => ReachFan(origin.X + rx * distance, origin.Y + ry * distance);
                double overhangRegionFactor = CantileverGeometry.RegionFactor(ReachFanAlong(overhangMiddle), normal);
                double anchorRegionFactor = double.IsNaN(anchorRegionMiddle) ? 1.0
                    : CantileverGeometry.RegionFactor(ReachFanAlong(anchorRegionMiddle), normal, anchorRegionMiddleToBoundary);
                factorized.Add(new FactorizedCantilever(ray, anchorRegionFactor, overhangRegionFactor));
            }
            results.Add(new FactorizedPointCantilevers(factorized, origin, original.DeepestBeforeLayerExit));
        }
        return results;
    }
}
