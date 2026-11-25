using Clipper2ZLib;

namespace StabilityAnalysis;

internal static class CurvedPathSwitch
{
    /// <summary>
    /// A point none of whose rays reaches probe depth - or the first layer, on a part not that tall - and none of whose
    /// rays is switched, switched from where it stands: one cantilever from the analysis point A along its own curved
    /// path to its curved path anchor E, on the ray of the fan nearest the direction A-E, switching at A itself. Its
    /// depth is read along the path as walked, as a switch option's past its switch is - see ReReadFromSwitchPoint -
    /// and whether it is aimed at E is decided as for any option - see SwitchOptionCantilevers. Before 2026-11-05 such
    /// a point kept only the rays that walked deepest, each a cantilever as long as its walk: on the DAP demo print a
    /// point beside a slot whose own path round the slot's end was 3mm took one walk 40mm long, 3.5 where the points
    /// around it read 0.007 - every switch option from a walk's end was longer than the point's own path, and none is
    /// taken that does not lead closer (HeadsForAnchor). Null where the point's own field has no path, or - unless
    /// always - a ray reaches probe depth. With always, the same cantilever for any point - see OwnPathConnection.
    /// </summary>
    internal static (Cantilever ray, Cantilever option)? SwitchFromPoint(PointCantilevers point, LayerProbe layerProbe, CurvedPathAnchorDistanceField.SavedField top,
        StabilityAnalysisSettings settings, Func<double, double> convexHullExit, bool always = false)
    {
        if (point.Rays.Count == 0
            || !always && point.Rays.Max(r => r.ReachedDepth) >= layerProbe.ProbeDepth - CantileverGeometry.SliceContactToleranceMm)
            return null;
        double ax = point.AnalysisPoint.X * StabilityAnalyser.MmPerClipperUnit, ay = point.AnalysisPoint.Y * StabilityAnalyser.MmPerClipperUnit;
        double path = top.CurvedPathAnchorDistanceNear(ax, ay);
        if (double.IsPositiveInfinity(path) || top.AnchorNear(ax, ay) is not { } anchor)
            return null;
        double toward = Math.Atan2(anchor.y - ay, anchor.x - ax);
        static double Off(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, 2 * Math.PI));
        var ray = point.Rays.MinBy(r => Off(r.Angle, toward))!;
        var option = ray.Copy();
        SwitchToCurvedPath(option, 0, layerProbe.DepthAlong(point.AnalysisPoint, ray.Angle, 0), path, layerProbe.ProbeDepth,
            convexHullExit(ray.Angle));
        SetSwitchAndPathAnchor(option, point.AnalysisPoint, ray.Angle, 0, top, settings.CurvedPathFieldCellSizeMm);
        return (ray, option);
    }

    /// <summary>
    /// Switches a ray by its curved path: the ray as it is out to the switch point - its own depth profile, and its
    /// walk where it walked - then a part as long as the path, along which nothing is measured. Its depth there goes
    /// on straight from the switch point at the ray's own slope up to it - the switch depth over the switch distance
    /// - but no steeper than the straight rise to probe depth at the path's end: either is a straight line from the
    /// switch point, so the weaker one is the one ending shallower, and the cantilever is never taken stiffer than
    /// that. At the path's end it steps down to probe depth: a path ends over material reaching straight down there,
    /// as a stem does. The curling part stays that of the ray's own walk - its curl end, or out to its exit where it
    /// did not walk. The ray then reaches probe depth and is in the spider, taken or not by the deflection it leaves -
    /// see ChooseSwitchOptionsByDeflection.
    /// </summary>
    internal static void SwitchToCurvedPath(Cantilever ray, double at, double depth, double path, double probeDepth, double convexHullExit)
    {
        double slope = at > 0 ? depth / at : 0;
        double end = Math.Min(probeDepth, depth + Math.Max(slope, 0) * (path - at));
        if (double.IsPositiveInfinity(ray.CurlEndDistance))
            ray.CurlEndDistance = Math.Max(Math.Min(path, convexHullExit), ray.LayerExitDistance);
        if (!double.IsNaN(ray.WalkEndDepth) && at >= ray.AnchorDistance)
        {
            // from its walk: the walk stays as it was out to the switch, the path follows
            var walk = ray.WalkProfile is { Length: > 0 } && ray.WalkLength > 0
                ? ray.WalkProfile.Where(p => p.Distance <= at + 1e-9).ToList() : new List<(double Distance, double Depth)>();
            if (walk.Count == 0 || walk[^1].Distance < at - 1e-9)
                walk.Add((at, depth));
            ray.WalkProfile = walk.Concat(new[] { (path, end), (path, probeDepth) }).ToArray();
        }
        else
        {
            // from the top layer: the ray ends at the switch point
            ray.AnchorDistance = at;
            ray.RampEndDepth = depth;
            ray.CliffStartDepth = depth;
            ray.WalkProfile = new[] { (path, end), (path, probeDepth) };
        }
        ray.WalkLength = path;
        ray.WalkDepth = probeDepth;
        ray.ReachedDepth = probeDepth;
        ray.SwitchPointDepth = depth;
    }

    /// <summary>
    /// A chosen switch option re-read from its switch point S to its curved path anchor E, where the path is more than
    /// StabilityAnalysisSettings.CurvedPathReReadShare of its lever: the ramp to probe depth at E that
    /// SwitchToCurvedPath assumes then decides most of the cantilever. The depth map is read along the straight line
    /// S-E every depth grid cell, and only then is each sample mapped onto the cantilever as the ramp was: by its
    /// distance to E, scaled to the switched part - progress toward E on an aimed cantilever, evenly over the path's
    /// length on one along its own ray - stepping down to probe depth at E as before. Where S-E crosses no
    /// material of the top layer - an open slot the path goes round, or the wall outside the top layer the path goes
    /// down to E - the depth runs straight from the material before the gap to the material after it, from S's own
    /// depth before the first and to probe depth at E after the last. One not aimed at E takes its path as walked
    /// instead - see Cantilever.CurvedPathProfile. Only the chosen are read, after the choice, which the ramps decided
    /// - and before it those aimed beside a direct ray, to be weighed against it - see
    /// SwitchOptionCantilevers.OptionsToCantilevers; each once.
    /// </summary>
    /// <param name="hullExitFrom">The convex hull exit from a point in a direction, mm - see
    /// CantileverGeometry.ConvexHullExitsFrom.</param>
    internal static void ReReadFromSwitchPoint(Cantilever ray, LayerProbe layerProbe, StabilityAnalysisSettings settings,
        Func<Point64, double, double> hullExitFrom)
    {
        if (ray.ReReadFromSwitchPoint || double.IsNaN(ray.SwitchPointDistance) || double.IsNaN(ray.CurvedPathAnchorX) || double.IsNaN(ray.SwitchPointX)
            || ray.WalkProfile is not { Length: > 0 } profile)
            return;
        ray.ReReadFromSwitchPoint = true;
        double s = ray.SwitchPointDistance, end = profile[^1].Distance;
        if (!(end > 0) || (end - s) / end <= settings.CurvedPathReReadShare)
            return;
        double probe = layerProbe.ProbeDepth;
        double dx = ray.CurvedPathAnchorX - ray.SwitchPointX, dy = ray.CurvedPathAnchorY - ray.SwitchPointY, length = Math.Sqrt(dx * dx + dy * dy);
        var read = new List<(double Distance, double Depth)>();
        foreach (var p in profile)
            if (p.Distance <= s + 1e-9)
                read.Add(p);
        // one not aimed at E is read along its path as walked - see Cantilever.CurvedPathProfile: S-E may cross only
        // powder where the path runs back through the part
        if (ray.CurvedPathProfile is { } walked)
            read.AddRange(walked);
        else
        {
            int n = Math.Max(1, (int)Math.Ceiling(length / settings.DepthMapCellSizeMm));
            var depth = new double[n + 1];
            depth[0] = ray.SwitchPointDepth;
            for (int i = 1; i < n; i++)
                depth[i] = Math.Min(probe, layerProbe.DepthAt(ray.SwitchPointX + dx * i / n, ray.SwitchPointY + dy * i / n));
            depth[n] = probe; // the path reaches probe depth at E, often down a wall outside the top layer
            // gaps: straight across from the material before to the material after
            for (int i = 1; i <= n; i++)
            {
                if (depth[i] > 0)
                    continue;
                int j = i;
                while (j <= n && depth[j] <= 0)
                    j++;
                for (int m = i; m < j; m++)
                    depth[m] = depth[i - 1] + (depth[j] - depth[i - 1]) * (m - i + 1) / (j - i + 1);
                i = j - 1;
            }
            // each sample placed as the switch option maps its path: by its distance to E, scaled to what is left of
            // the lever at S - on an aimed cantilever |A-E| - |P-E|, behind A where S is further from E than A is
            for (int i = 0; i <= n; i++)
                if (i == n || depth[i] != depth[i + 1] || (i > 0 && depth[i] != depth[i - 1]))
                    read.Add((end - length * (n - i) / n * (end - s) / length, depth[i]));
        }
        ray.WalkProfile = read.ToArray();

        // It curls as a ray along S-E would: out to where S-E leaves the convex hull of the point's contour - the
        // convex hull exit from S - mapped as the samples are, but not short of its own exit. Its own direction may run
        // out over the edge at once while its lever runs on along it: on the cut end of a half dome, a switch option
        // 9 degrees off the cut face curled 1.4mm where its lever ran 25mm along the face.
        // where its path passes under the top layer with a gap, it curls out to there - see
        // Cantilever.CurlEndFromCurvedPathWalk
        double hull = hullExitFrom(new Point64(ray.SwitchPointX / StabilityAnalyser.MmPerClipperUnit, ray.SwitchPointY / StabilityAnalyser.MmPerClipperUnit), Math.Atan2(dy, dx));
        if (hull > 0 && !ray.CurlEndFromCurvedPathWalk)
            ray.CurlEndDistance = Math.Max(end - (length - Math.Min(hull, length)) * (end - s) / length, ray.LayerExitDistance);
    }

    /// <summary>
    /// Sets on a switched ray its switch distance - at, along the ray from origin - and its curved path anchor E: where
    /// its curved path reaches the window's bottom, carried in the field. A switch within a cell of the window's bottom
    /// is its own anchor. Nothing where the field has no path from the switch.
    /// </summary>
    internal static void SetSwitchAndPathAnchor(Cantilever switched, Point64 origin, double angle, double at,
        CurvedPathAnchorDistanceField.SavedField field, double cellMm)
    {
        double sx = (origin.X + Math.Cos(angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit;
        double sy = (origin.Y + Math.Sin(angle) * at / StabilityAnalyser.MmPerClipperUnit) * StabilityAnalyser.MmPerClipperUnit;
        double distance = field.CurvedPathAnchorDistanceNear(sx, sy);
        if (double.IsPositiveInfinity(distance))
            return;
        switched.SwitchPointDistance = at;
        (switched.SwitchPointX, switched.SwitchPointY) = (sx, sy);
        switched.CurvedPathStartField = field;
        if (distance < cellMm)
            (switched.CurvedPathAnchorX, switched.CurvedPathAnchorY) = (sx, sy);
        else if (field.AnchorNear(sx, sy) is { } anchor)
            (switched.CurvedPathAnchorX, switched.CurvedPathAnchorY) = anchor;
    }

    /// <summary>
    /// A switch option's profile laid onto the line from A at angle theta to its curved path anchor E: every point of
    /// it placed by how far it has come toward E, |A-E| - |P-E|. On a cone with its anchor near the axis that is the
    /// distance from the rim, and a path heading for E keeps its length. Along the ray to the switch S by the point's
    /// own distance to E, never back once the ray passes E; the path after S, whose points are not known, evenly over
    /// what is left, its depth ramping from S's to the probe depth at E. Null where the path ends at S.
    /// </summary>
    internal static Cantilever? TowardAnchor(Cantilever option, double ax, double ay, double theta)
    {
        double ex = option.CurvedPathAnchorX - ax, ey = option.CurvedPathAnchorY - ay, total = Math.Sqrt(ex * ex + ey * ey);
        double pathEnd = option.WalkProfile is { Length: > 0 } walk ? walk[^1].Distance : option.EndDistance;
        double s = option.SwitchPointDistance;
        if (pathEnd <= s)
            return null;
        double ux = Math.Cos(option.Angle), uy = Math.Sin(option.Angle);
        double along = ex * ux + ey * uy, across = Math.Abs(ex * uy - ey * ux);
        double Progress(double x)
        {
            double a = Math.Min(x, Math.Max(along, 0));
            return total - Math.Sqrt((along - a) * (along - a) + across * across);
        }
        double atSwitch = Progress(s);
        var aimed = option.Copy();
        MapDistances(aimed, x => x <= s ? Progress(x) : atSwitch + (x - s) * (total - atSwitch) / (pathEnd - s));
        aimed.Angle = theta;
        aimed.SwitchPointDistance = atSwitch;
        // the switched path's last two points, its end at the ramped depth and the step down to probe depth there:
        // the ramp goes straight to probe depth at E
        if (aimed.WalkProfile is { Length: >= 2 } profile)
            aimed.WalkProfile = profile[..^2].Append(profile[^1]).ToArray();
        return aimed;
    }

    // Every distance along a ray mapped by f; infinite ones stay as they are.
    private static void MapDistances(Cantilever r, Func<double, double> f)
    {
        double F(double x) => double.IsFinite(x) ? f(x) : x;
        r.AnchorDistance = F(r.AnchorDistance);
        r.LayerExitDistance = F(r.LayerExitDistance);
        r.WalkLength = F(r.WalkLength);
        r.WalkEndDistance = F(r.WalkEndDistance);
        r.CurlEndDistance = F(r.CurlEndDistance);
        r.MaxAnchorRegionLength = F(r.MaxAnchorRegionLength);
        if (r.WalkProfile != null) r.WalkProfile = r.WalkProfile.Select(p => (F(p.Distance), p.Depth)).ToArray();
        if (r.DepthProfile != null) r.DepthProfile = r.DepthProfile.Select(p => (F(p.Distance), p.Depth)).ToArray();
        if (r.DepthSteps != null) r.DepthSteps = r.DepthSteps.Select(p => (F(p.Distance), p.Level)).ToArray();
        if (r.LevelEntry != null) r.LevelEntry = r.LevelEntry.Select(F).ToArray();
        if (r.LevelFinalEntry != null) r.LevelFinalEntry = r.LevelFinalEntry.Select(F).ToArray();
    }
}
