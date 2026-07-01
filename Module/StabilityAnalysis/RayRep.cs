using StabilityAnalysis;

public class RayRep
{
    public double FarthestDistanceInComponent;
    public double ClosestMaxRankIntersection;
    public bool DirectionConnectionToMid;
    public double Orientation;
    public double ClosestContourIntersection;
    public int MaxRank;

    public RayRep(double farthestDistanceInComponent, double orientation, double closestContourIntersection, int maxRank, double closestMaxRankIntersection, bool directionConnectionToMid)
    {
        FarthestDistanceInComponent = farthestDistanceInComponent;
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;
        this.MaxRank = maxRank;
        ClosestMaxRankIntersection = closestMaxRankIntersection;
        DirectionConnectionToMid = directionConnectionToMid;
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
