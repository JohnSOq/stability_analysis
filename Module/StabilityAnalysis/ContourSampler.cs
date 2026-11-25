using Clipper2ZLib;

namespace StabilityAnalysis;

internal static class ContourSampler
{
    // Contour sampling for analysis points. The spacing is the coarseness knob; the corner threshold is what
    // makes coarsening safe, since sharp vertices stay in the sample set at any spacing.
    internal const double ContourPointSpacingMm = 1;
    private const double CornerPointThresholdDeg = 135;
    private const double DirectionChangeThresholdDeg = 45;

    // Contour segments shorter than this are merged away before sampling. Coordinates are quantised to 1um,
    // so anything at that scale carries no reliable direction.
    private const double MinContourSegmentLengthMm = 0.005;

    /// <summary>The contour points of a closed contour, each with its inward unit normal - see SampleContour.</summary>
    internal static List<ContourPoint> Sample(Path64 path)
    {
        SampleContour(path, out var contourPointsAndNormals, ContourPointSpacingMm, CornerPointThresholdDeg, DirectionChangeThresholdDeg);
        return contourPointsAndNormals;
    }

    /// <summary>
    /// Samples analysis points along a whole closed contour at approximately <paramref name="spacing"/>
    /// intervals, plus any vertex that two geometric criteria mark as critical - those are kept no matter how
    /// coarse the spacing gets:
    ///
    ///  1. Sharp corners: a single vertex whose interior angle is below
    ///     <paramref name="cornerPointThresholdDeg"/>. These are the least supported spots on the contour
    ///     (tips and spikes).
    ///  2. Accumulated direction change: a vertex where the contour direction has swung more than
    ///     <paramref name="directionChangeThresholdDeg"/> away from the direction it had at the previous
    ///     forced sample. Criterion 1 alone is blind to a "smooth" corner - a 90 degree turn subdivided into
    ///     100 shallow segments trips no single-vertex test, yet the turn is just as critical - so this
    ///     criterion walks the contour and forces a fresh sample every time the heading drifts too far.
    ///
    /// The remaining points are then filled in between consecutive forced samples, each stretch split into
    /// equal steps of at most <paramref name="spacing"/>, so the forced samples stay exact and the fill stays
    /// evenly spread. Note the fill points deliberately do NOT reset the criterion-2 heading reference: on a
    /// gently curving contour the spacing already covers the curve, and resetting there would only add
    /// redundant points.
    ///
    /// Both angles are measured on the material side. Clipper orients these contours so the material is
    /// always to the left of travel - counter-clockwise for outer contours, clockwise for holes - so the same
    /// test works for both: a straight contour measures 180 degrees, a sharp material tip approaches 0, and a
    /// hole's corner measures 270 degrees (correctly *not* treated as a critical point).
    /// </summary>
    /// <param name="path">Closed contour; the repeated closing vertex is optional.</param>
    /// <param name="contourPointsAndNormals">Sample points paired with their inward (into-material) unit
    /// normal.</param>
    /// <param name="spacing">Target distance in mm between successive samples.</param>
    /// <param name="cornerPointThresholdDeg">Interior angle in degrees below which a vertex is always sampled.</param>
    /// <param name="directionChangeThresholdDeg">
    /// Heading change in degrees, accumulated since the previous forced sample, that forces a new one.
    /// This is scale free: it bounds how far the contour can turn between samples regardless of how finely
    /// the turn is subdivided, so a small rounded feature gets roughly 360/threshold points around it.
    /// </param>
    private static void SampleContour(Path64 path, out List<ContourPoint> contourPointsAndNormals,
        double spacing, double cornerPointThresholdDeg, double directionChangeThresholdDeg)
    {
        contourPointsAndNormals = new List<ContourPoint>();

        if (spacing <= 0)
            throw new ArgumentOutOfRangeException(nameof(spacing), spacing, "Spacing must be positive.");

        var vertices = WithoutShortSegments(path);

        int n = vertices.Count;
        if (n < 3)
            return; // not a contour

        // Per-segment geometry. Segment k runs from vertex k to vertex k+1 (wrapping at the end).
        var segmentLengthMm = new double[n];
        var segmentNormal = new Point64[n];
        var arcAtVertexMm = new double[n];
        double perimeterMm = 0;
        for (int k = 0; k < n; k++)
        {
            Point64 a = vertices[k], b = vertices[(k + 1) % n];
            arcAtVertexMm[k] = perimeterMm;
            segmentLengthMm[k] = Math.Sqrt(Clipper.DistanceSqr(a, b)) * StabilityAnalyser.MmPerClipperUnit;
            segmentNormal[k] = Normalize(new Point64(a.Y - b.Y, b.X - a.X)); // left of travel = into the material
            perimeterMm += segmentLengthMm[k];
        }

        if (perimeterMm <= 0)
            return;

        // --- Criterion 1: sharp corners.
        var mustSample = SharpCorners(vertices, cornerPointThresholdDeg);

        // --- Criterion 2: accumulated direction change since the last forced sample.
        MarkDirectionChanges(vertices, mustSample, directionChangeThresholdDeg);

        // Collect the forced samples. Ascending k keeps them sorted by arc length.
        var forcedArcMm = new List<double>();
        var forcedPoint = new List<Point64>();
        var forcedNormal = new List<Point64>();
        for (int k = 0; k < n; k++)
        {
            if (!mustSample[k])
                continue;

            // Bisector of the two adjacent inward normals. It collapses only on a 180-degree reversal
            // (a zero-width spike), where the outgoing segment's normal is the sensible stand-in.
            Point64 bisector = segmentNormal[(k - 1 + n) % n] + segmentNormal[k];
            forcedArcMm.Add(arcAtVertexMm[k]);
            forcedPoint.Add(vertices[k]);
            forcedNormal.Add(Clipper.DistanceSqr(bisector, new Point64(0, 0)) > 0 ? Normalize(bisector) : segmentNormal[k]);
        }

        // Sample positions along the perimeter: every forced vertex, plus evenly spaced fill between them.
        // forcedIndex >= 0 marks a forced sample, -1 a fill point taken from the segment it lands on.
        // The anchor guarantees at least one forced sample, so this always has something to span between.
        var samples = new List<(double arcMm, int forcedIndex)>();
        for (int i = 0; i < forcedArcMm.Count; i++)
        {
            samples.Add((forcedArcMm[i], i));

            // Distance to the next forced sample, wrapping past the start of the loop. With a single
            // forced sample this is the whole perimeter.
            double gapMm = forcedArcMm[(i + 1) % forcedArcMm.Count] - forcedArcMm[i];
            if (gapMm <= 0)
                gapMm += perimeterMm;

            int count = Math.Max(1, (int)Math.Round(gapMm / spacing));
            for (int j = 1; j < count; j++)
                samples.Add(((forcedArcMm[i] + j * gapMm / count) % perimeterMm, -1));
        }

        samples.Sort((x, y) => x.arcMm.CompareTo(y.arcMm));

        // Walk the sorted samples once, advancing a single segment cursor.
        contourPointsAndNormals.Capacity = samples.Count;
        int segment = 0;
        foreach (var (arcMm, forcedIndex) in samples)
        {
            while (segment < n - 1 && arcMm >= arcAtVertexMm[segment] + segmentLengthMm[segment])
                segment++;

            Point64 contourPoint, inwardNormal;
            if (forcedIndex >= 0)
            {
                contourPoint = forcedPoint[forcedIndex];
                inwardNormal = forcedNormal[forcedIndex];
            }
            else
            {
                double t = Math.Clamp((arcMm - arcAtVertexMm[segment]) / segmentLengthMm[segment], 0, 1);
                Point64 a = vertices[segment], b = vertices[(segment + 1) % n];
                contourPoint = new Point64(a.X + t * (b.X - a.X), a.Y + t * (b.Y - a.Y));
                inwardNormal = segmentNormal[segment];
            }

            contourPointsAndNormals.Add(new ContourPoint(contourPoint, inwardNormal));
        }
    }

    // Drops the repeated closing vertex and any segment too short to carry a meaningful direction.
    // Slicing leaves behind micro-segments a single coordinate unit long; their direction is quantisation
    // noise, and a vertex next to one gets a normal built from that noise. That produced normals pointing
    // out of the region, which made the inward offset fail, which left a zero-length cantilever and an
    // infinite stiffness downstream. Merging them away is the fix at source.
    private static List<Point64> WithoutShortSegments(Path64 path)
    {
        double minSegmentSqr = Math.Pow(MinContourSegmentLengthMm / StabilityAnalyser.MmPerClipperUnit, 2);
        var vertices = new List<Point64>(path.Count);
        foreach (var point in path)
        {
            if (vertices.Count == 0 || Clipper.DistanceSqr(vertices[vertices.Count - 1], point) >= minSegmentSqr)
                vertices.Add(point);
        }
        // the closing segment has to clear the same bar, otherwise the wrap-around direction is noise too
        while (vertices.Count >= 2 && Clipper.DistanceSqr(vertices[0], vertices[vertices.Count - 1]) < minSegmentSqr)
            vertices.RemoveAt(vertices.Count - 1);
        return vertices;
    }

    // Criterion 1 of SampleContour, sharp corners. Purely local, so it does not depend on where the walk starts.
    private static bool[] SharpCorners(List<Point64> vertices, double cornerPointThresholdDeg)
    {
        int n = vertices.Count;
        var mustSample = new bool[n];
        for (int k = 0; k < n; k++)
        {
            int previous = (k - 1 + n) % n;
            Point64 before = vertices[previous], at = vertices[k], after = vertices[(k + 1) % n];

            double inX = at.X - before.X, inY = at.Y - before.Y;
            double outX = after.X - at.X, outY = after.Y - at.Y;

            // Signed left-turn angle from the incoming to the outgoing segment; interior angle is its
            // supplement, so a left turn (into the material) sharpens the corner.
            double turnDeg = Math.Atan2(inX * outY - inY * outX, inX * outX + inY * outY) * 180.0 / Math.PI;
            if (180.0 - turnDeg < cornerPointThresholdDeg)
                mustSample[k] = true;
        }
        return mustSample;
    }

    // --- Criterion 2: accumulated direction change since the last forced sample. Anchor the walk on a
    // sharp corner when there is one, so the result does not depend on an arbitrary starting vertex.
    // The anchor itself is always sampled: the walk measures drift forward from it and stops before
    // coming back round, so without a sample there the closing stretch of the loop would be the one
    // place the drift bound does not hold (a smooth closed contour would get one oversized gap).
    private static void MarkDirectionChanges(List<Point64> vertices, bool[] mustSample, double directionChangeThresholdDeg)
    {
        int n = vertices.Count;
        int anchor = Array.IndexOf(mustSample, true);
        if (anchor < 0)
            anchor = 0;
        mustSample[anchor] = true;

        double referenceX = vertices[(anchor + 1) % n].X - vertices[anchor].X;
        double referenceY = vertices[(anchor + 1) % n].Y - vertices[anchor].Y;
        for (int step = 1; step < n; step++)
        {
            int k = (anchor + step) % n;
            double dirX = vertices[(k + 1) % n].X - vertices[k].X;
            double dirY = vertices[(k + 1) % n].Y - vertices[k].Y;

            if (!mustSample[k])
            {
                // Unsigned angle between this segment and the heading at the last forced sample, so a swing
                // out and back (an S-bend returning to the same heading) does not accumulate spuriously.
                double deviationDeg = Math.Abs(Math.Atan2(referenceX * dirY - referenceY * dirX,
                                                          referenceX * dirX + referenceY * dirY)) * 180.0 / Math.PI;
                if (deviationDeg > directionChangeThresholdDeg)
                    mustSample[k] = true;
            }

            if (mustSample[k])
            {
                referenceX = dirX;
                referenceY = dirY;
            }
        }
    }

    private static Point64 Normalize(Point64 vector)
    {
        var dx = vector.X;
        var dy = vector.Y;
        var length = Math.Sqrt(dx * dx + dy * dy) * StabilityAnalyser.MmPerClipperUnit;
        return new Point64(vector, 1.0 / length);
    }
}
