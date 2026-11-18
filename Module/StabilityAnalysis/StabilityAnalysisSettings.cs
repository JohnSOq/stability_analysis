/// <summary>Whether the anchor path distance takes part - see AnchorPathField.</summary>
public enum AnchorPathMode
{
    /// <summary>Not computed.</summary>
    Off,

    /// <summary>
    /// A ray that does not reach probe depth itself is completed by its anchor path - see
    /// ParallelStabilityAnalyser.FindAnchorPathSwitches; a ray reaching probe depth may switch to a support it crosses
    /// on the way - see ParallelStabilityAnalyser.SwitchDirectRays. A switch whose path runs on down a shell is aimed
    /// at its path anchor, one into a pin or round a body keeps its ray - see ParallelStabilityAnalyser.SwitchAiming. Which
    /// of them a point takes is chosen by the deflection they leave - see ParallelStabilityAnalyser.SwitchesByDeflection.
    /// </summary>
    SwitchRays
}

public class StabilityAnalysisSettings
{
    public ProcessParameters ProcessParameters;
    public double MidDeformationScale;

    /// <summary>
    /// Upper bound on the free length of the outer cantilever, in mm. A ray whose anchor is nearer than this
    /// keeps its own shorter length; the cap only ever shortens. Leaving the free length uncapped makes it
    /// scale as 1/tan(overhang), and that forces the deflection to
    /// scale as its square: two overhangs sampled down to the same depth have identical section profiles and
    /// differ only by a uniform stretch of the whole chain, so their deflections are locked at that stretch
    /// squared however the taper is modelled. Every depth band then carries the same ratio, which is why
    /// deepening the probe never moved it. Capping by length instead lets two overhangs reach different
    /// depths over the same span, so the angle enters through how fast the section thickens rather than
    /// through the span alone.
    ///
    /// Paired with ProbeWindowMm: a ray reaches the probe depth at probeDepth/tan(overhang), so setting
    /// the cap equal to the probe depth makes it bind at exactly 45 degrees. Everything shallower than that -
    /// which is everything still analysed, since FullyStableWallAngleDeg resolves 45 degrees and above as
    /// self-supporting - gets the full lever, while locally well-anchored rays keep their short one.
    ///
    /// Currently effectively off - both Program.cs and the correctness test pass 1000, so every ray keeps its
    /// own anchor distance. An earlier 6.0 was calibrated against two overhang angles; measured against the
    /// five angles and five widths in teststabilityanalysis_core it costs more than it buys. Going from 6.0
    /// to uncapped, as error against the FE ratios:
    ///
    ///   width 3mm vs 6mm    +40% -> +6%        15 degrees vs 20    -14% -> +7%
    ///   width 12mm vs 6mm   -23% -> -4%        30 degrees vs 20    +16% -> -9%
    ///
    /// So a flat cap was the main reason thin and medium fingers were wrong, not the anchor rotation. One
    /// thing gets worse uncapped: 10 degrees overshoots by +47%, which is the 1/tan(overhang) scaling above
    /// reasserting itself. The shallowest angles are where a cap is genuinely needed; it just should not bind
    /// on the rest, which is what a flat Math.Min cannot express.
    ///
    /// Not a reason either way, but measured here and worth recording: the same bar sampled at two heights.
    /// FE puts z=7mm at 2.06x z=2.7mm, and the model gives 1.02 capped, 1.17 uncapped - so both miss by about
    /// half and uncapping narrows the gap slightly. That one is not about the lever at all. On a tilted bar
    /// every layer overhangs, so tilt accumulates up the build and the tip integrates all of it; deflection
    /// comes out near-linear in height. The model anchors each point to a base it treats as rigid and has no
    /// term for an anchor that is itself displaced, which is the same gap that leaves the hollow cone
    /// backwards.
    /// </summary>
    public double AnchorDistanceCapMm;

    /// <summary>
    /// Vertical spacing between analysed layers, in mm. Only every nth slice is analysed, n chosen so the
    /// step lands closest to this height, so it trades run time against how finely the result field is
    /// sampled up the build. It does not change any analysed value - only which layers get one.
    /// </summary>
    public double AnalysisLayerHeightMm;

    /// <summary>
    /// How deep below the top layer the depth ladder is built, in mm. This is what a ray walks down to find
    /// its anchor, so it bounds every reported StableDepth and therefore the section depth the cantilever
    /// model sees. Note it no longer sets the cantilever's free length - see AnchorDistanceCapMm - but it
    /// still caps the taper slope a ray can measure, and deepening it costs a Clipper intersection per extra
    /// ladder entry on every analysed layer.
    /// </summary>
    public double ProbeWindowMm;

    /// <summary>Number of directions in each ray fan's sectors. Also the resolution of the shrinkage factorization.</summary>
    public int RayCount = 40;

    /// <summary>
    /// Candidate rays on either side of each ray that look for supports for it to switch to. They only read the depth
    /// along them for its maxima: where one crosses a support, the ray evaluates a switch candidate at that distance
    /// along itself - see GridRayCaster.SectorSupportDistances. With 2 the sector's 5 rays are 1.8 degrees apart,
    /// 0.31mm at 10mm and 0.63mm at 20mm, and a pin 1mm wide is crossed out to about 30mm, where the rays alone, 9
    /// degrees apart, miss most of them. 0 is off.
    /// </summary>
    public int SwitchCandidateRaysEachSide = 2;

    /// <summary>Cell size of the depth map the rays are cast on, in mm - see GridRayCaster.</summary>
    public double DepthGridCellMm = 0.05;

    /// <summary>Whether the anchor path distance takes part - see AnchorPathMode.</summary>
    public AnchorPathMode AnchorPath = AnchorPathMode.SwitchRays;

    /// <summary>Cell size of the anchor path field, in mm - see AnchorPathField.</summary>
    public double AnchorPathCellMm = 0.5;

    /// <summary>
    /// Whether a cell of the anchor path field is material where the layer touches it, rather than only where it covers
    /// the cell's centre. A pin thinner than the cell's diagonal falls between centres in some layers, and one layer
    /// without it cuts every path down it: pins 0.6mm across, 2mm apart and leaning 45 degrees left a part standing on
    /// them free floating, with no switch option for any of its rays. Touched, pins 0.15 and 0.6mm across, leaning 15 or
    /// 45 degrees, read alike. Of the 2D and FE sets only the leaning T moves, by 0.5%; on the DAP demo print 1.7% of the
    /// points change, four in five down, at about 5% more run time. Off is the default until 2026-10-27.
    /// </summary>
    public bool AnchorPathTouchedCells = true;

    /// <summary>
    /// Where the shortest of the connections a point takes - see ParallelStabilityAnalyser.ConnectionLength - is longer
    /// than this many times the point's own anchor path, the fan has missed the support that path reaches: one cantilever
    /// from the analysis point along its own path is added to those it takes, as built where nothing reaches probe depth
    /// (CompleteFromPoint). On the DAP demo print a point whose own path round a slot's end was 2.7mm, its one direct ray
    /// a 54mm walk down a wall, read 3.18 against 0.007 around it. Measured connection over own path: median 1.0, 99.9%
    /// below 1.9 on the test parts, 9.9 on the DAP print. 1.2 did as well on DAP, but moved more test points. Not where
    /// the point's own path in the top layer enters another region - see ParallelStabilityAnalyser.OwnPathLeavesRegion.
    /// Infinity for none, as before 2026-11-06.
    /// </summary>
    public double OwnPathConnectionFactor = 1.5;

    /// <summary>
    /// Whether the area of the top layer that is new since the analysed layer before - a bridge's first layer, a flat
    /// or nearly flat overhang - is analysed inside the contour as well: from points on a world grid at the contour's
    /// point spacing, where they lie at least InteriorPointClearance of that spacing from every analysis point on the
    /// contour, each analysed as a contour point is but from where it lies, with no inward normal. A new region that
    /// stands on nothing - the lowest point of a hanging feature - is unsupported, its interior points too. Off by
    /// default: the contour points alone, as before.
    /// </summary>
    public bool InteriorPoints = false;

    /// <summary>
    /// Whether a contour point that fails the fully-stable test - no material at the probe depth where a 45 degree wall
    /// would have receded to - is tested once more, halfway in. A wall thinner than that offset ends before the test
    /// point however steep it is: a 0.2mm cap leaning 5 degrees failed the test at 0.2mm and was analysed from behind
    /// it, where its completions, read as solid sections, took the point to -0.003. Material halfway in at the probe
    /// depth is steeper than 45 degrees as well. Off: one test, as before 2026-11-17.
    /// </summary>
    public bool ThinWallStableProbe = true;

    /// <summary>
    /// Whether the gap rule for a switch option - see ParallelStabilityAnalyser.SwitchAiming.GapAtEnd and FirstGap - looks
    /// at the top layer of the point's own part only, and never curls the lever past where its ray leaves the top layer
    /// and the hull of the point's contour: a switch S beyond the further of the two caps the curl there; one within
    /// keeps the gap cap, out to S and on along the path under the top layer up to the gap. On a ladder of
    /// 0.3mm blades at 10 degrees joined by pins, the bottom blade's slanted rays walked down it and their paths ran on
    /// down its own side edge to its foot; the first 0.5mm field cell of a path touched the next blade's section in the
    /// top layer, with powder between, so the path read as a pin under an overhang: not aimed, its cap moved from its
    /// exit, 2.4mm, out to its switch at the walk's end, 12.2mm. The point read 0.146 where the same blade alone, a
    /// finger, read 0.042. Off: the whole top layer, and the cap out to S and on to the gap, as before 2026-11-17.
    /// </summary>
    public bool OwnPartGapRule = false;

    /// <summary>
    /// The share of its lever past which a chosen completion is re-read from its switch point S to its path anchor E on
    /// the depth map, instead of taking the straight ramp to probe depth at E - see
    /// ParallelStabilityAnalyser.ReadCompletionFromSwitch. The ramp is fine where the path is short against the ray;
    /// on a rim beside an open slot, where nearly the whole lever is path, it ran to 15mm deep half way where the path
    /// was 4.5mm, and the point read 0.022 instead of the exact path's 0.066.
    /// </summary>
    public double CompletionReanalysisShare = 1.0 / 3;

    /// <summary>
    /// How many times the stretch of a switch option's path from its switch point S to its end is halved to find where
    /// the path first passes under the top layer with a gap, where it ends with one - see
    /// ParallelStabilityAnalyser.SwitchAiming.FirstGap: so many points looked at, the gap placed to 1/32 of the stretch
    /// at 5. Looking at every saved layer, at the depth grid's resolution, took a pin wedge's run from 5 to 28s.
    /// </summary>
    public int GapCheckBisections = 5;

    public StabilityAnalysisSettings(double midDeformationScale, ProcessParameters processParameters,
        double anchorDistanceCapMm, double analysisLayerHeightMm, double probeWindowMm)
    {
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        AnchorDistanceCapMm = anchorDistanceCapMm;
        AnalysisLayerHeightMm = analysisLayerHeightMm;
        ProbeWindowMm = probeWindowMm;
    }
}
