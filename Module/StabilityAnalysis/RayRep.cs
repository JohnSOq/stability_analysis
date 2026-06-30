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