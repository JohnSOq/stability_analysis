using StabilityAnalysis;

/// <summary>
/// representation of a ray which analyses distance to mid and distance to contour only.
/// </summary>
public class MidRayRep
{
    public double FarthestDistanceInComponent;
    public double ClosestMaxRankIntersection;
    public bool DirectionConnectionToMid;
    public double Orientation;
    public double ClosestContourIntersection;
    public int MaxRank;

    public MidRayRep(double farthestDistanceInComponent, double orientation, double closestContourIntersection, int maxRank, double closestMaxRankIntersection, bool directionConnectionToMid)
    {
        FarthestDistanceInComponent = farthestDistanceInComponent;
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;
        this.MaxRank = maxRank;
        ClosestMaxRankIntersection = closestMaxRankIntersection;
        DirectionConnectionToMid = directionConnectionToMid;
    }
}

public class FullRankRayRep
{
    public Dictionary<int, double> RankToDistance;
    public double Orientation;
    public double ClosestContourIntersection;
    public int OriginRank;

    public FullRankRayRep(Dictionary<int, double> rankToDistance, double orientation, double closestContourIntersection)
    {
        RankToDistance = rankToDistance;
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;

        int maxZeroDistanceRank = -1;
        foreach (var kvp in rankToDistance)
        {
            if (kvp.Value == 0 && kvp.Key > maxZeroDistanceRank)
            {
                maxZeroDistanceRank = kvp.Key;
            }
        }

        OriginRank = maxZeroDistanceRank;
    }
}



public class SegmentedRayRep
{
    private Point2D Origin;
    public double ClosestMaxRankIntersection;
    public double ClosestContourIntersection;
    public List<RaySegment> Segments;
    public int MaxRank;
    public double Orientation;

    public SegmentedRayRep(Point2D origin, double closestMaxRankIntersection, double closestContourIntersection, List<RaySegment> segments, int maxRank, double orientation)
    {
        Origin = origin;
        ClosestMaxRankIntersection = closestMaxRankIntersection;
        ClosestContourIntersection = closestContourIntersection;
        Segments = segments;
        MaxRank = maxRank;
        Orientation = orientation;
    }
}

public class RaySegment
{
    public double distanceFromTip;
    public double approximateRank;
    public SingleLayerRayCastResult RaysFromSegmentCenter;

    public RaySegment(double distanceFromTip, double approximateRank, SingleLayerRayCastResult raysFromSegmentCenter)
    {
        this.distanceFromTip = distanceFromTip;
        this.approximateRank = approximateRank;
        RaysFromSegmentCenter = raysFromSegmentCenter;
    }
}
