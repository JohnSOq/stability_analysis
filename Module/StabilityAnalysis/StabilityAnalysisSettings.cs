namespace StabilityAnalysis;

public class StabilityAnalysisSettings
{
    public ProcessParameters ProcessParameters;

    /// <summary>
    /// Vertical spacing between analysed layers, in mm. Only every nth slice is analysed, n chosen so the
    /// step lands closest to this height, so it trades run time against how finely the result field is
    /// sampled up the build. It does not change any analysed value - only which layers get one.
    /// </summary>
    public double AnalysisLayerSpacingMm;

    /// <summary>
    /// How deep below the top layer the graded levels are built, in mm. This is what a ray walks down to find
    /// its anchor, so it bounds every reported DeepestBeforeLayerExit and therefore the section depth the cantilever
    /// model sees. It also caps the taper slope a ray can measure, and deepening it costs a Clipper intersection
    /// per extra level on every analysed layer.
    /// </summary>
    public double MaxProbeDepthMm;

    /// <summary>
    /// The wall angle from horizontal at and above which a contour point is fully stable and not analysed: the
    /// material under it falls away no steeper - see LayerPreparation.PlaceAnalysisPoint. 45 degrees, the classic
    /// self-supporting limit; higher sends the walls between to the analysis too.
    /// </summary>
    public double FullyStableWallAngleDeg = 45;

    /// <summary>Number of directions in each ray fan's sectors. Also the resolution of the shrinkage
    /// factorization.</summary>
    public int RayCount = 40;

    /// <summary>
    /// Number of additional lines left and right of each cantilever direction along which the depth is read for
    /// switch options. They make sure pin supports are seen even with a coarse ray fan: where one crosses a support,
    /// the ray gets a switch option at that distance along itself - see LayerProbe.SupportDistancesBeside. With 2
    /// the sector's 5 lines are 1.8 degrees apart, 0.31mm at 10mm and 0.63mm at 20mm, and a pin 1mm wide is crossed
    /// out to about 30mm, where the rays alone, 9 degrees apart, miss most of them.
    /// </summary>
    public int SupportSearchLinesEachSide = 2;

    /// <summary>Cell size of the depth map the rays are cast on, in mm - see LayerProbe.</summary>
    public double DepthMapCellSizeMm = 0.05;

    /// <summary>Cell size of the curved path field, in mm - see CurvedPathAnchorDistanceField.</summary>
    public double CurvedPathFieldCellSizeMm = 0.5;

    /// <summary>
    /// If even the shortest connection a point takes - see SwitchOptionChoice.ConnectionLength - is longer than
    /// this many times the point's own curved path, the fan has missed something: one cantilever from the analysis
    /// point along its own path is added to those it takes, as built where nothing reaches probe depth
    /// (SwitchFromPoint). On the DAP demo print a point whose own path round a slot's end was 2.7mm, its one direct ray
    /// a 54mm walk down a wall, read 3.18 against 0.007 around it. Measured connection over own path: median 1.0, 99.9%
    /// below 1.9 on the test parts, 9.9 on the DAP print. 1.2 did as well on DAP, but moved more test points. Not where
    /// the point's own path in the top layer enters another region - see SwitchOptionChoice.OwnPathLeavesRegion.
    /// </summary>
    public double OwnPathConnectionFactor = 1.5;

    /// <summary>
    /// Whether the area of the top layer that is new since the analysed layer before - a bridge's first layer, a flat
    /// or nearly flat overhang - is analysed inside the contour as well: from points on a world grid at the contour's
    /// point spacing, where they lie at least InteriorPointClearance of that spacing from every analysis point on the
    /// contour, each analysed as a contour point is but from where it lies, with no inward normal. A new region that
    /// stands on nothing - the lowest point of a hanging feature - is unsupported, its interior points too. On by
    /// default since 2026-11-26: on the DAP demo thruster it added 809 points to 2.58 million, left every contour
    /// point's value unchanged, peaked below the contour points around it and cost 1% run time; without it a closed
    /// bridge's lid has no point at all.
    /// </summary>
    public bool InteriorPoints = true;

    /// <summary>
    /// The share of its lever past which a chosen switch option is re-read from its switch point S to its curved path
    /// anchor E on the depth map, instead of taking the straight ramp to probe depth at E - see
    /// CurvedPathSwitch.ReReadFromSwitchPoint. The ramp is fine where the path is short against the ray;
    /// on a rim beside an open slot, where nearly the whole lever is path, it ran to 15mm deep half way where the path
    /// was 4.5mm, and the point read 0.022 instead of the exact path's 0.066.
    /// </summary>
    public double CurvedPathReReadShare = 1.0 / 3;

    /// <summary>
    /// How many times the stretch of a switch option's path from its switch point S to its end is halved to find where
    /// the path first passes under the top layer with a gap, where it ends with one - see
    /// SwitchOptionCantilevers.FirstGap: so many points looked at, the gap placed to 1/32 of the
    /// stretch at 5. Looking at every saved layer, at the depth grid's resolution, took a pin wedge's run from 5 to
    /// 28s.
    /// </summary>
    public int GapCheckBisections = 5;

    public StabilityAnalysisSettings(ProcessParameters processParameters, double analysisLayerSpacingMm, double maxProbeDepthMm)
    {
        ProcessParameters = processParameters;
        AnalysisLayerSpacingMm = analysisLayerSpacingMm;
        MaxProbeDepthMm = maxProbeDepthMm;
    }
}
