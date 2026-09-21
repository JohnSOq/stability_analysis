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

    /// <summary>
    /// Depth at which this ray's own taper stops rising, i.e. the last depth reached strictly nearer than
    /// the anchor. Where a thin feature runs into a much deeper body - a finger growing off a block - the
    /// depths from here up to MaxDepth are all first reached at the same distance, because the bucket
    /// regions are nested and the body sits inside every one of them. That plateau is the body, not the
    /// feature, so taking MaxDepth as the far end of the taper smears the body's depth back along the
    /// feature and makes it far too stiff. Equals MaxDepth when there is no such plateau, which is the
    /// ordinary tapered overhang.
    /// </summary>
    public double RampEndDepth;

    /// <summary>
    /// Free length of the outer cantilever: the distance to this ray's anchor, but never longer than
    /// StabilityAnalysisSettings.CantileverLeverLengthMm. Capped here rather than in the cantilever model so
    /// that everything downstream agrees on where the cantilever ends - the mid region begins there, and the
    /// shrinkage factorisation for that region is sampled there. Reading the uncapped anchor instead left a
    /// stretch between the two that belonged to neither, and had the factorisation characterising material
    /// well beyond the span it was weighting.
    ///
    /// ClosestMaxDepthIntersection stays as measured: the taper slope is inferred from the depth the ray
    /// actually reached and the distance it took to get there, so that pair has to survive the cap.
    /// </summary>
    public double LeverLength;

    public MidRayRep( double orientation, double closestContourIntersection, double maxDepth, double closestMaxDepthIntersection, bool maxDepthReachesContour = false)
    {
        Orientation = orientation;
        ClosestContourIntersection = closestContourIntersection;
        MaxDepth = maxDepth;
        ClosestMaxDepthIntersection = closestMaxDepthIntersection;
        MaxDepthReachesContour = maxDepthReachesContour;
        RampEndDepth = maxDepth;
        LeverLength = closestMaxDepthIntersection;
    }
}

public class FactorizedMidRayRep : MidRayRep
{
    public double FactorizationAtMid;
    public double FactorizationDownCenter;

    public FactorizedMidRayRep(MidRayRep baseRayRep, double factorizationAtMid, double factorizationDownCenter) : base(baseRayRep.Orientation, baseRayRep.ClosestContourIntersection, baseRayRep.MaxDepth, baseRayRep.ClosestMaxDepthIntersection, baseRayRep.MaxDepthReachesContour)
    {
        RampEndDepth = baseRayRep.RampEndDepth;
        LeverLength = baseRayRep.LeverLength;
        FactorizationAtMid = factorizationAtMid;
        FactorizationDownCenter = factorizationDownCenter;
    }
}

