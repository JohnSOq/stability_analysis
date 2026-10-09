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
    /// Where RampEndDepth is a knee, the probe level just deeper than it: the ray only reached that level at its
    /// anchor, the cliff into the body, so the taper's depth at the anchor lies between the two. Infinite where
    /// there is no knee.
    /// </summary>
    public double RampNextDepth = double.PositiveInfinity;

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

    /// <summary>
    /// Free length and base depth of this ray's cantilever when it sits on a thin tilted wall that carries on
    /// down past the top contour - see SimplifiedRayCaster.ExtendTiltedWallLevers. Zero when not extended,
    /// which is every ray except those. Seen from the side such a wall is a solid lever of the full height it
    /// runs down, not a sheet as deep as the wall is thick, so the cantilever takes both its span and its root
    /// depth from where the walk down the wall ended.
    ///
    /// Deliberately kept on the ray and nowhere else: the point's StableDepth, the ray selection, the
    /// factorisation and the mid region all still see the ray as it was cast.
    /// </summary>
    public double TiltedWallLeverLength;
    public double TiltedWallDepth;

    /// <summary>
    /// Where along the ray a few intermediate depths are first reached, shallowest first - see
    /// SimplifiedRayCaster.SampleTaperProfiles. With the tip and the ray's own end point they give the
    /// cantilever's real depth profile instead of a straight taper between the two. Null when not sampled.
    /// </summary>
    public (double Distance, double Depth)[]? TaperSamples;

    /// <summary>
    /// Grid ray caster only: for every level of the depth ladder, deepest first, where along the ray it is
    /// first entered, or +infinity. What the polygon caster recasts the ray for, recorded in one march.
    /// </summary>
    internal double[]? LevelEntry;

    /// <summary>The free length the cantilever is built on: the walked lever for a ray on a thin tilted wall, otherwise LeverLength.</summary>
    public double CantileverLeverLength => TiltedWallDepth > 0 ? TiltedWallLeverLength : LeverLength;

    /// <summary>
    /// The part of the cantilever's lever that runs along the top surface, out to where the ray leaves the top
    /// layer contour. For every ray that was not walked this is the whole lever.
    /// </summary>
    public double SurfaceLeverLength => Math.Min(CantileverLeverLength, ClosestContourIntersection);

    /// <summary>
    /// The part of the lever beyond the top contour, which only the walk down a tilted wall can reach - see
    /// SimplifiedRayCaster.ExtendTiltedWallLevers. Zero for every ray that was not walked.
    /// </summary>
    public double SubsurfaceLeverLength => CantileverLeverLength - SurfaceLeverLength;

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
    /// <summary>
    /// How much of the anchor's motion the cantilever keeps, from the mid region of the top layer around its middle -
    /// see SimplifiedRayCaster.FactorizeTipSide. 1 unless more of it lies on the tip's side of that point than on the
    /// anchor's, and 1 where the ray has no mid region.
    /// </summary>
    public double FactorizationAtMid;
    public double FactorizationDownCenter;

    /// <summary>
    /// How much of the shrinkage moment the cantilever keeps, from the overhang of the top layer around its middle -
    /// see SimplifiedRayCaster.FactorizeTipSide. 1 unless more of it lies on the tip's side of that point than on the
    /// anchor's, as around the cantilevers of a dome, where the ring wraps round the tip side.
    /// </summary>
    public double FactorizationDownMiddle = 1.0;

    public FactorizedMidRayRep(MidRayRep baseRayRep, double factorizationAtMid, double factorizationDownCenter,
        double factorizationDownMiddle = 1.0) : base(baseRayRep.Orientation, baseRayRep.ClosestContourIntersection, baseRayRep.MaxDepth, baseRayRep.ClosestMaxDepthIntersection, baseRayRep.MaxDepthReachesContour)
    {
        RampEndDepth = baseRayRep.RampEndDepth;
        RampNextDepth = baseRayRep.RampNextDepth;
        LeverLength = baseRayRep.LeverLength;
        TiltedWallLeverLength = baseRayRep.TiltedWallLeverLength;
        TiltedWallDepth = baseRayRep.TiltedWallDepth;
        TaperSamples = baseRayRep.TaperSamples;
        FactorizationAtMid = factorizationAtMid;
        FactorizationDownCenter = factorizationDownCenter;
        FactorizationDownMiddle = factorizationDownMiddle;
    }
}

