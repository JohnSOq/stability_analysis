using Clipper2Lib;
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
    public double MaxDepth;

    public MidRayRep(double farthestDistanceInComponent, double orientation, double closestContourIntersection, double maxDepth, double closestMaxRankIntersection, bool directionConnectionToMid)
    {
        FarthestDistanceInComponent = farthestDistanceInComponent;
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;
        MaxDepth = maxDepth;
        ClosestMaxRankIntersection = closestMaxRankIntersection;
        DirectionConnectionToMid = directionConnectionToMid;
    }
}

public class FactorizedMidRayRep : MidRayRep
{
    public double FactorizationAtMid;
    public double FactorizationDownCenter;

    public FactorizedMidRayRep(MidRayRep baseRayRep, double factorizationAtMid, double factorizationDownCenter) : base(baseRayRep.FarthestDistanceInComponent, baseRayRep.Orientation, baseRayRep.ClosestContourIntersection, baseRayRep.MaxDepth, baseRayRep.ClosestMaxRankIntersection, baseRayRep.DirectionConnectionToMid)
    {
        FactorizationAtMid = factorizationAtMid;
        FactorizationDownCenter = factorizationDownCenter;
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
    public Point2D Origin;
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



public class RankedSegmentedRayRep
{
    public Point64 TipPosition;
    public double MaxRankDistance;
    public int MaxRank;
    public double MaxRankRegionLength;




}

public class RankedSegment
{
    public int Rank;
    public double DistanceFromTip;


}