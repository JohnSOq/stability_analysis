using Clipper2ZLib;
using StabilityAnalysis;

/// <summary>
/// representation of a ray which analyses distance to mid and distance to contour only.
/// </summary>
public class MidRayRep
{
    public double ClosestMaxDepthIntersection;
    public double Orientation;
    public double ClosestContourIntersection;
    public double MaxDepth;

    /// <summary>
    /// True when the reached depth region continues without interruption from where the ray enters it out to
    /// where the ray leaves the top layer contour, i.e. the ray never drops back to a shallower depth on its
    /// way out. Such a ray is anchored all the way to the contour even if it did not reach the deepest depth
    /// found at this analysis point.
    /// </summary>
    public bool MaxDepthReachesContour;

    /// <summary>
    /// True when a continuous run of material connects this ray to the deepest anchor found at its analysis
    /// point, established by walking down the un-intersected slices (see
    /// SimplifiedRayCaster.ResolveAnchoringByDescent). Lets a ray on a tilted wall count as anchored even
    /// though it never reached the deepest depth itself, while still rejecting a floating shelf.
    /// </summary>
    public bool AnchoredToGlobalMaxDepth;

    public MidRayRep( double orientation, double closestContourIntersection, double maxDepth, double closestMaxDepthIntersection, bool maxDepthReachesContour = false)
    {
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;
        MaxDepth = maxDepth;
        ClosestMaxDepthIntersection = closestMaxDepthIntersection;
        MaxDepthReachesContour = maxDepthReachesContour;
    }
}

public class FactorizedMidRayRep : MidRayRep
{
    public double FactorizationAtMid;
    public double FactorizationDownCenter;

    public FactorizedMidRayRep(MidRayRep baseRayRep, double factorizationAtMid, double factorizationDownCenter) : base(baseRayRep.Orientation, baseRayRep.ClosestContourIntersection, baseRayRep.MaxDepth, baseRayRep.ClosestMaxDepthIntersection, baseRayRep.MaxDepthReachesContour)
    {
        FactorizationAtMid = factorizationAtMid;
        FactorizationDownCenter = factorizationDownCenter;
    }
}

