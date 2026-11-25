namespace StabilityAnalysis;

/// <summary>
/// One ray's walk down a wall: the pivot so far - where along the ray the material at the depth reached begins -
/// and every depth on the way, as the walk's depth profile.
/// </summary>
internal sealed class RayWalk
{
    private readonly List<(double Distance, double Depth)> _points = new();

    /// <summary>Where along the ray the walk stands: the pivot so far, the walked cantilever's length.</summary>
    public double Entry { get; private set; }
    public double Depth { get; private set; }

    /// <summary>
    /// Whether the walk stopped at a bend: a slice whose material, connected to the stretch the walk stands on,
    /// begins nearer to the free edge than the pivot so far - the wall turning back. A wall dropping straight
    /// down is no bend - a cone-like part may run at constant diameter for a while.
    /// </summary>
    public bool Bent { get; private set; }

    /// <param name="entry">Where along the ray it reached its DepthBeforeLayerExit: the walk starts from there.</param>
    public RayWalk(double entry, double depth)
    {
        Entry = entry;
        Depth = depth;
        _points.Add((entry, depth));
    }

    /// <summary>
    /// One slice deeper, whose connected material begins nextEntry along the ray; false, and the walk ends, where
    /// that is nearer than the pivot so far - the bend. Where the pivot does not move the wall drops straight
    /// down there, which the profile keeps as a step: the depth on arriving and the deepest it drops to, at the
    /// same distance.
    /// </summary>
    public bool Step(double nextEntry, double depth)
    {
        if (nextEntry < Entry - CantileverGeometry.SliceContactToleranceMm)
        {
            Bent = true;
            return false;
        }
        Entry = Math.Max(Entry, nextEntry);
        Depth = depth;
        var last = _points[^1];
        if (Entry > last.Distance + CantileverGeometry.SliceContactToleranceMm)
            _points.Add((Entry, depth));
        else if (_points.Count >= 2 && _points[^2].Distance >= last.Distance - CantileverGeometry.SliceContactToleranceMm)
            _points[^1] = (last.Distance, depth); // further down the same drop
        else
            _points.Add((last.Distance, depth));
        return true;
    }

    /// <summary>
    /// Writes the walk onto the ray: how deep it reached, read on the graded levels; where it carried the pivot
    /// out past the ray's own lever, the walked cantilever with its depth profile; and the curl end, where the
    /// curling part ends: where the walk exceeds the convex hull exit, but not before the ray's exit -
    /// max(min(walk length, convex hull exit), exit), the walk length 0 where it carried the pivot no further.
    /// A switched ray keeps that curl end.
    /// </summary>
    /// <param name="convexHullExit">How far the point's contour reaches in the ray's direction.</param>
    /// <param name="depthStep">How far apart the walk probed its slices; the profile is kept to that.</param>
    public void Finish(Cantilever ray, double convexHullExit, IReadOnlyList<double> levelDepths, double depthStep)
    {
        ray.ReachedDepth = Math.Max(ray.DepthBeforeLayerExit, LevelAtOrAbove(levelDepths, Depth));
        (ray.WalkEndDistance, ray.WalkEndDepth) = (Entry, Depth);
        ray.WalkSteps = _points.ToArray();
        // Only a walk that actually carried the pivot further out than the ray's own lever lengthens the
        // cantilever. A wall that falls straight down keeps its entry where it was and is left alone.
        bool lengthens = Depth > ray.DepthBeforeLayerExit + CantileverGeometry.SliceContactToleranceMm && Entry > ray.AnchorDistance + CantileverGeometry.SliceContactToleranceMm;
        ray.CurlEndDistance = Math.Max(Math.Min(lengthens ? Entry : 0, convexHullExit), ray.LayerExitDistance);
        if (!lengthens)
            return;
        ray.WalkLength = Entry;
        ray.WalkDepth = Depth;
        var kept = Simplify(_points, depthStep);
        ray.WalkProfile = kept.Skip(1).ToArray(); // without the start, which the cantilever has as its anchor
    }

    // The deepest level no deeper than depth.
    private static double LevelAtOrAbove(IReadOnlyList<double> levelDepths, double depth)
    {
        foreach (double level in levelDepths)
            if (level <= depth + CantileverGeometry.SliceContactToleranceMm)
                return level;
        return 0;
    }

    // Douglas-Peucker on depth: drops the points that lie within one probed step of the straight line through
    // the ones kept, which the walk could not tell from that line anyway. A straight wall comes down to its
    // two ends, a wall that stays thin and then drops into a stem to its bend and the drop.
    private static List<(double Distance, double Depth)> Simplify(List<(double Distance, double Depth)> points, double tolerance)
    {
        var keep = new bool[points.Count];
        keep[0] = keep[^1] = true;
        var stack = new Stack<(int, int)>();
        stack.Push((0, points.Count - 1));
        while (stack.Count > 0)
        {
            var (a, b) = stack.Pop();
            if (b - a < 2)
                continue;
            var (s0, d0) = points[a];
            var (s1, d1) = points[b];
            int worst = -1;
            double worstOff = tolerance;
            for (int k = a + 1; k < b; k++)
            {
                // the points between two at one distance are on that drop
                double line = s1 > s0 ? d0 + (d1 - d0) * (points[k].Distance - s0) / (s1 - s0) : points[k].Depth;
                double off = Math.Abs(points[k].Depth - line);
                if (off > worstOff)
                {
                    worstOff = off;
                    worst = k;
                }
            }
            if (worst < 0)
                continue;
            keep[worst] = true;
            stack.Push((a, worst));
            stack.Push((worst, b));
        }
        return points.Where((_, k) => keep[k]).ToList();
    }
}
