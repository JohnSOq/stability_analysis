
/// <summary>
/// representation of a ray which analyses distance to mid and distance to contour only.
/// </summary>
public class Ray
{
    public double AnchorDistance;
    public double Orientation;
    public double ExitDistance;
    public double MaxDepth;

    /// <summary>
    /// True when the reached depth region continues without interruption from where the ray enters it out to
    /// where the ray leaves the top layer contour, i.e. the ray never drops back to a shallower depth on its
    /// way out. Such a ray is anchored all the way to the contour even if it did not reach the deepest depth
    /// found at this analysis point.
    /// </summary>
    public bool MaxDepthReachesExit;

    /// <summary>
    /// Depth at which this ray's own taper stops rising: where a thin feature runs into a much deeper body - a finger
    /// growing off a block - the depth it holds up to that cliff, the deeper levels all first reached at the anchor
    /// because the ladder regions are nested and the body sits inside every one of them. That plateau is the body,
    /// not the feature, so taking MaxDepth as the far end of the taper smears the body's depth back along the
    /// feature and makes it far too stiff. Equals MaxDepth when there is no such plateau, which is the ordinary
    /// tapered overhang. See GridRayCaster.ResolveRampEndDepths.
    /// </summary>
    public double RampEndDepth;

    /// <summary>
    /// Where RampEndDepth ends in a cliff, the probe level just deeper than it: the ray only reached that level at its
    /// anchor, the cliff into the body, so the taper's depth at the anchor lies between the two. Infinite where
    /// there is no cliff.
    /// </summary>
    public double RampNextDepth = double.PositiveInfinity;

    /// <summary>
    /// Free length of the outer cantilever: the distance to this ray's anchor, but never longer than
    /// StabilityAnalysisSettings.AnchorDistanceCapMm. Capped here rather than in the cantilever model so
    /// that everything downstream agrees on where the cantilever ends - the mid region begins there, and the
    /// shrinkage factorization for that region is sampled there. Reading the uncapped anchor instead left a
    /// stretch between the two that belonged to neither, and had the factorization characterising material
    /// well beyond the span it was weighting.
    ///
    /// AnchorDistance stays as measured: the taper slope is inferred from the depth the ray
    /// actually reached and the distance it took to get there, so that pair has to survive the cap.
    /// </summary>
    public double CappedAnchorDistance;

    /// <summary>
    /// Free length and base depth of this ray's cantilever when it sits on a thin tilted wall that carries on
    /// down past the top contour - see GridRayCaster.WalkDownTiltedWalls. Zero when not extended,
    /// which is every ray except those. Seen from the side such a wall is a solid lever of the full height it
    /// runs down, not a sheet as deep as the wall is thick, so the cantilever takes both its span and its root
    /// depth from where the walk down the wall ended.
    ///
    /// The point's StableDepth, the factorization and the mid region still see the ray as it was cast; only
    /// the spider looks at how deep the walk got - see ReachedDepth.
    /// </summary>
    public double WalkLength;
    public double WalkDepth;

    /// <summary>
    /// How deep this ray reaches: its MaxDepth, or the depth its walk got down to where that is deeper, read on
    /// the depth ladder so that it compares with the MaxDepth of the point's other rays. The spider takes the
    /// rays reaching the deepest of their point. Counts a walk whose wall falls straight down as well, which
    /// does not lengthen the cantilever and leaves WalkLength at zero.
    /// </summary>
    public double ReachedDepth;

    /// <summary>
    /// The walk's own depth profile past where the ray reached its MaxDepth: where along the ray each depth is
    /// first reached, the last entry being (WalkLength, WalkDepth). The cantilever follows it rather than a
    /// straight line to the walk's end, which a wall that stays thin until it drops into a stem is not. Null
    /// for every ray that was not walked.
    /// </summary>
    public (double Distance, double Depth)[]? WalkProfile;

    /// <summary>
    /// Where the walk ended, whether it lengthened the cantilever or not: how far along the ray its pivot stood and
    /// how deep it got. A ray that does not reach probe depth is completed by an anchor path from there. NaN for a ray
    /// that was not walked.
    /// </summary>
    public double WalkEndDistance = double.NaN, WalkEndDepth = double.NaN;

    /// <summary>
    /// The walk as it went, unsimplified: per slice it stepped onto, where along the ray its pivot stood and how deep -
    /// the wall's near face. What the depth past the exit is read along - see GridRayCaster.WallDepthAt. Null for a
    /// ray that was not walked.
    /// </summary>
    internal (double Distance, double Depth)[]? WalkPath;

    /// <summary>
    /// The cap node: where the cantilever's curling part ends, from the analysis point. That is where the
    /// unidirectional walk - which stops at its first bend - exceeds the contour bound - how far the point's contour reaches in this ray's direction,
    /// past which the walk carries on under powder - but not before the ray's exit: max(min(walk length, contour
    /// bound), exit). A switched ray keeps it, or curls out to its exit where it did not walk. Infinite for every
    /// other ray that was not walked, whose lever ends before its exit anyway.
    /// </summary>
    public double CapDistance = double.PositiveInfinity;

    /// <summary>
    /// Whether CapDistance is where a completion's path first passes under the top layer with a gap - see
    /// ParallelStabilityAnalyser.SwitchAiming.Aimed - which the re-read from its switch point keeps.
    /// </summary>
    internal bool CapAlongPath;

    /// <summary>
    /// For a completion not aimed at its path anchor: its depth profile past its switch point along its path as walked -
    /// see ParallelStabilityAnalyser.SwitchAiming.WalkedProfile - which the re-read from its switch point takes in place
    /// of the straight line to its anchor. Null otherwise.
    /// </summary>
    internal (double Distance, double Depth)[]? PathProfile;

    /// <summary>
    /// Whether the completion has been re-read from its switch point - see ParallelStabilityAnalyser.ReadCompletionFromSwitch.
    /// </summary>
    internal bool ReadFromSwitch;

    /// <summary>
    /// How far the top layer runs on behind the anchor, mm, where that is not along the ray's own direction: for a
    /// completion left along its own ray, along the line from the analysis point through its path anchor E - see
    /// SwitchAiming.Aimed. NaN: the ray's exit less its lever's end.
    /// </summary>
    internal double AnchorSpan = double.NaN;

    /// <summary>
    /// The cantilever's depth profile between the tip and the ray's own end point, instead of a straight taper
    /// between the two - see GridRayCaster.SampleDepthProfiles: where along the ray each depth is reached, in order
    /// along it. Null when not sampled.
    /// </summary>
    public (double Distance, double Depth)[]? DepthProfile;

    /// <summary>
    /// Whether the depth profile falls back somewhere - deepening over a support or a rib under the cantilever and
    /// thinning again behind it - so that it steps down where it does, rather than only ever deepening.
    /// </summary>
    public bool DepthProfileFalls;

    /// <summary>
    /// Where the ray reaches its ramp depth in a cliff at its anchor, the depth it holds right up to the cliff: the
    /// deepest level it entered before the anchor, the levels between that and the ramp depth all entered at the
    /// anchor at once - 0 where that is the top layer itself, a skin thinner than the first level. NaN where the ray
    /// deepens on a ramp. A thin skin running into a deep wall otherwise had no sample between tip and anchor - the
    /// skin's levels are entered at the start, the wall's at the anchor - and became a straight taper from the tip
    /// down to the wall's foot, a solid wedge thousands of times too stiff.
    /// </summary>
    public double HeldDepth = double.NaN;

    /// <summary>
    /// For every level of the depth ladder, deepest first, where along the ray it is first entered, or +infinity,
    /// recorded in the ray's one march.
    /// </summary>
    internal double[]? LevelEntry;

    /// <summary>
    /// Where each level's last stretch before the anchor begins, the one it holds all the way there - see
    /// GridRayCaster.FindDepthFalls; null where that is LevelEntry, wherever the depth only grows.
    /// </summary>
    internal double[]? LevelFinalEntry;

    /// <summary>
    /// Where, out to its anchor, the deepest level under the ray changes, and to which - its index, the level count
    /// for none; the last is the anchor and its level. Only for a ray whose depth falls back before its anchor - see
    /// GridRayCaster.FindDepthFalls; null where it only grows, LevelEntry then saying all.
    /// </summary>
    internal (double Distance, int Level)[]? DepthSteps;

    /// <summary>
    /// How long the mid region - the top layer from where the cantilever ends out to the ray's exit, whose shrinkage turns
    /// the cantilever's root - may be at most; unlimited but for a direct ray switched to a support under it, which keeps
    /// the mid region its direct cantilever had - see ParallelStabilityAnalyser.SwitchDirectRays.
    /// </summary>
    public double MidRegionLimit = double.PositiveInfinity;

    /// <summary>
    /// For a ray switched to an anchor path: how far along the ray it switches, mm, and where its path reaches the
    /// window's bottom - its path anchor, the centre of that anchor path field cell, mm. NaN on a ray that does not
    /// switch, and the anchor NaN where it is not known - see ParallelStabilityAnalyser.AimAtPathAnchor. A cantilever
    /// aimed at its anchor measures the switch along A-E, as all its distances.
    /// </summary>
    public double SwitchAt = double.NaN, PathAnchorX = double.NaN, PathAnchorY = double.NaN;

    /// <summary>
    /// For a ray switched to an anchor path: the switch point S itself, mm, and the cantilever's depth there - what
    /// ParallelStabilityAnalyser.ReadCompletionFromSwitch reads the completion from. NaN on a ray that does not switch.
    /// </summary>
    public double SwitchX = double.NaN, SwitchY = double.NaN, SwitchDepth = double.NaN;

    /// <summary>
    /// For a ray switched to an anchor path: the field its path was taken in - the top layer's, or for a walk's end
    /// below it, the field of the layer there - whose window bottom its anchor is a cell of.
    /// </summary>
    internal StabilityAnalysis.AnchorPathField.LayerDistances? PathField;

    /// <summary>A copy of the ray, its arrays shared: what a candidate switch is completed on - see
    /// ParallelStabilityAnalyser.SwitchDirectRays.</summary>
    internal Ray Copy() => (Ray)MemberwiseClone();

    /// <summary>The distance to the cantilever's end: the walked length for a walked ray, otherwise CappedAnchorDistance.</summary>
    public double EndDistance => WalkDepth > 0 ? WalkLength : CappedAnchorDistance;

    /// <summary>
    /// The part of the cantilever's lever that runs along the top surface, out to where the ray leaves the top
    /// layer contour. For every ray that was not walked this is the whole lever.
    /// </summary>
    public double LengthBeforeExit => Math.Min(EndDistance, ExitDistance);

    public Ray( double orientation, double exitDistance, double maxDepth, double anchorDistance, bool maxDepthReachesExit = false)
    {
        Orientation = orientation;
        ExitDistance = exitDistance;
        MaxDepth = maxDepth;
        AnchorDistance = anchorDistance;
        MaxDepthReachesExit = maxDepthReachesExit;
        RampEndDepth = maxDepth;
        CappedAnchorDistance = anchorDistance;
        ReachedDepth = maxDepth;
    }
}

public class FactorizedRay : Ray
{
    /// <summary>
    /// How much of the anchor's motion the cantilever keeps, from the mid region of the top layer around its middle -
    /// see RayGeometry.FactorizeTipSide. 1 unless more of it lies on the tip's side of that point than on the
    /// anchor's, and 1 where the ray has no mid region.
    /// </summary>
    public double MidFactor;

    /// <summary>
    /// How much of the shrinkage moment the cantilever keeps, from the overhang of the top layer around its middle -
    /// see RayGeometry.FactorizeTipSide. 1 unless more of it lies on the tip's side of that point than on the
    /// anchor's, as around the cantilevers of a dome, where the ring wraps round the tip side.
    /// </summary>
    public double OverhangFactor = 1.0;

    public FactorizedRay(Ray baseRay, double midFactor, double overhangFactor = 1.0) : base(baseRay.Orientation, baseRay.ExitDistance, baseRay.MaxDepth, baseRay.AnchorDistance, baseRay.MaxDepthReachesExit)
    {
        RampEndDepth = baseRay.RampEndDepth;
        RampNextDepth = baseRay.RampNextDepth;
        CappedAnchorDistance = baseRay.CappedAnchorDistance;
        WalkLength = baseRay.WalkLength;
        WalkDepth = baseRay.WalkDepth;
        ReachedDepth = baseRay.ReachedDepth;
        WalkProfile = baseRay.WalkProfile;
        WalkEndDistance = baseRay.WalkEndDistance;
        WalkEndDepth = baseRay.WalkEndDepth;
        CapDistance = baseRay.CapDistance;
        DepthProfile = baseRay.DepthProfile;
        DepthProfileFalls = baseRay.DepthProfileFalls;
        HeldDepth = baseRay.HeldDepth;
        MidRegionLimit = baseRay.MidRegionLimit;
        SwitchAt = baseRay.SwitchAt;
        AnchorSpan = baseRay.AnchorSpan;
        MidFactor = midFactor;
        OverhangFactor = overhangFactor;
    }
}

