using System.Globalization;
using System.Text;

namespace StabilityAnalysis;

/// <summary>
/// Paints the analysis onto the part's own surface: reads the part's STL, refines it as finely as the analysis
/// samples it, gives every surface point the deflection of the analysed contour points beside it, and writes a
/// VTK polydata file (.vtp) that ParaView opens directly - colour it by Deflection.
///
/// The results are points on the contour of every analysed layer, so a surface point takes them from the two
/// analysed layers it lies between. On each it takes the nearest contour point facing the same way as the surface
/// - so the two faces of a thin wall do not swap values - no further off sideways than the surface itself runs
/// between the two heights, plus one contour spacing; the value is then linear in height between the two layers.
/// A surface facing straight up or down - a top face, a flat overhang - lies along no contour and has no data.
/// An STL built of shells that touch keeps the faces where they do, inside the part; given the layers' outlines,
/// such a face is told apart from one with no data, and shows the value of the material around it.
/// </summary>
public static class SurfaceExporter
{
    /// <summary>One analysed contour point: where it is, what the analysis found there, which way its contour faces.</summary>
    public readonly record struct Sample(double X, double Y, double Z, double Deflection, bool Unsupported, double InwardX, double InwardY);

    /// <summary>What a surface point shows, in the Status array.</summary>
    public enum Status
    {
        NoData = 0,       // no analysed contour point beside it, or the surface faces straight up or down; Deflection 0
        Analysed = 1,     // Deflection holds the deflection; 0 on a fully stable point
        Unsupported = 2,  // the region does not reach the plate yet; Deflection -1, as the analysis reports it
        NotEvaluated = 3, // no cantilever reached a stable depth; Deflection NaN, as the analysis reports it
        Internal = 4,     // a face inside the part, where two shells of the STL touch; Deflection is the nearest analysed point's
    }

    /// <summary>
    /// The outlines of every layer, filled as the analysis fills them - nonzero winding - to tell whether a place
    /// holds material.
    /// </summary>
    public sealed class LayerOutlines
    {
        private readonly double[] _heights;
        private readonly (Point2D[] points, double minY, double maxY)[][] _polylines;

        public LayerOutlines(IEnumerable<PolylineLayer> layers)
        {
            var sorted = layers.OrderBy(l => l.Height).ToArray();
            _heights = sorted.Select(l => l.Height).ToArray();
            _polylines = sorted.Select(l => l.Polylines.Where(p => p.Points.Count >= 3)
                .Select(p => (p.Points.ToArray(), p.Points.Min(q => q.Y), p.Points.Max(q => q.Y))).ToArray()).ToArray();
        }

        /// <summary>The height of the layer nearest to z, or NaN without layers.</summary>
        public double NearestHeight(double z) => _heights.Length == 0 ? double.NaN : _heights[NearestLayer(z)];

        /// <summary>Whether the layer nearest to z holds material at (x, y).</summary>
        public bool HasMaterial(double z, double x, double y)
        {
            if (_heights.Length == 0)
                return false;
            int winding = 0;
            foreach (var (points, minY, maxY) in _polylines[NearestLayer(z)])
            {
                if (y < minY || y >= maxY)
                    continue;
                for (int k = 0; k < points.Length; k++)
                {
                    Point2D a = points[k], b = points[(k + 1) % points.Length];
                    double left = (b.X - a.X) * (y - a.Y) - (x - a.X) * (b.Y - a.Y);
                    if (a.Y <= y && b.Y > y && left > 0)
                        winding++;
                    else if (a.Y > y && b.Y <= y && left < 0)
                        winding--;
                }
            }
            return winding != 0;
        }

        private int NearestLayer(double z)
        {
            int i = Array.BinarySearch(_heights, z);
            if (i >= 0)
                return i;
            i = ~i;
            return i == 0 ? 0 : i == _heights.Length || z - _heights[i - 1] <= _heights[i] - z ? i - 1 : i;
        }
    }

    // A face whose normal leans less than this from vertical is taken as facing straight up or down. The STL's
    // vertices are single precision, which leaves a truly horizontal face this much off.
    private const double HorizontalTolerance = 1e-4;

    // Refined triangles whose normals differ by more than this do not share a vertex, so a wall and the flat
    // face it meets each keep their own value at the edge between them. ParaView's own default feature angle.
    private const double FeatureAngleDeg = 30;

    // A face with no analysed point of its own is inside the part where the slice holds material this far out in
    // front of it - past where the slice runs between the face's height and the slice's. Well beyond the 0.003 to
    // 0.02mm the STL and its slices lie apart on InnoSpace, well within any material covering a face.
    private const double MaterialProbeMm = 0.1;

    // Refinement halves every edge that is too long each pass; this many passes shrink any edge 2^40 times.
    private const int MaxRefinementPasses = 40;

    // How finely the surface is refined in height by default, against one contour spacing (1mm) sideways: chosen
    // 2026-10-12 as fine enough to show where an overhang starts, at a tenth of the size of resolving every
    // analysed layer - see Refine.
    public const double DefaultHeightResolutionMm = 0.3;

    /// <summary>Maps the results of every analysed layer onto the STL and writes the surface to vtpPath.</summary>
    /// <param name="layers">Per analysed layer, its height and its results.</param>
    /// <param name="heightResolutionMm">How finely the surface is refined in height; 0 for DefaultHeightResolutionMm - see Refine.</param>
    /// <param name="outlines">The layers' outlines, to find the faces inside the part; without, they have no data.</param>
    public static void Export(string stlPath, IEnumerable<(double height, LayerStabilityAnalysisResult result)> layers, string vtpPath,
        double heightResolutionMm = 0, LayerOutlines? outlines = null)
    {
        var samples = new List<Sample>();
        foreach (var (height, result) in layers)
            foreach (var s in result.Stabilies)
                samples.Add(new Sample(s.Center.X, s.Center.Y, height, s.Stability.ZDeformation, s.Stability.Unsupported,
                    s.InwardNormal.X, s.InwardNormal.Y));
        Export(stlPath, samples, vtpPath, heightResolutionMm, outlines);
    }

    /// <summary>Maps the points of a wholeJob.csv written by ParaViewExporter onto the STL and writes the surface.</summary>
    public static void ExportFromCsv(string stlPath, string csvPath, string vtpPath, double heightResolutionMm = 0,
        LayerOutlines? outlines = null)
    {
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var samples = ReadCsv(csvPath);
        Console.WriteLine($"surface: read {samples.Count} analysed points ({watch.Elapsed.TotalSeconds:F1}s)");
        Export(stlPath, samples, vtpPath, heightResolutionMm, outlines);
    }

    public static void Export(string stlPath, IReadOnlyList<Sample> samples, string vtpPath, double heightResolutionMm = 0,
        LayerOutlines? outlines = null)
    {
        var watch = System.Diagnostics.Stopwatch.StartNew();
        var surface = MapOntoStl(stlPath, samples, heightResolutionMm, outlines);
        WriteVtp(vtpPath, surface);
        Console.WriteLine($"surface: {surface.Polys.Count} triangles, {surface.Status.Count(s => s != Status.NoData && s != Status.Internal)} of " +
                          $"{surface.Points.Count} points carry results, {surface.Status.Count(s => s == Status.Internal)} lie inside the part " +
                          $"-> {vtpPath} ({watch.Elapsed.TotalSeconds:F1}s)");
    }

    /// <summary>The refined surface with what every point of it shows.</summary>
    public sealed record MappedSurface(List<(double x, double y, double z)> Points, List<(double x, double y, double z)> Normals,
        List<(int a, int b, int c)> Polys, float[] Deflection, Status[] Status);

    public static MappedSurface MapOntoStl(string stlPath, IReadOnlyList<Sample> samples, double heightResolutionMm = 0,
        LayerOutlines? outlines = null)
    {
        var watch = System.Diagnostics.Stopwatch.StartNew();
        void Progress(string step) => Console.WriteLine($"surface: {step} ({watch.Elapsed.TotalSeconds:F1}s)");
        var (positions, triangles) = ReadStl(stlPath);
        Progress($"read {triangles.Count} triangles, {positions.Count} vertices");
        // An STL's triangles turn anticlockwise seen from outside; one written the other way round would have every
        // face looking into the part, and every contour would seem to face away from it.
        if (triangles.Sum(t => Normal(positions, t.a, t.b, t.c).Dot(new Vector(positions[t.a].x, positions[t.a].y, positions[t.a].z))) < 0)
            triangles = triangles.Select(t => (t.a, t.c, t.b)).ToList();
        var heights = samples.Select(s => s.Z).Distinct().OrderBy(z => z).ToArray();
        if (heights.Length == 0)
            throw new ArgumentException("No analysed points to map.", nameof(samples));

        // How finely the analysis samples the surface: one contour spacing along each layer, and the step between
        // analysed layers in height.
        double spacing = ParallelStabilityAnalyser.AnalysisPointSpacingMm;
        double layerStep = heights.Length > 1
            ? heights.Zip(heights.Skip(1), (a, b) => b - a).OrderBy(d => d).ElementAt((heights.Length - 1) / 2)
            : spacing;

        double heightStep = heightResolutionMm > 0 ? heightResolutionMm : DefaultHeightResolutionMm;
        var detail = new DetailCells(samples, spacing, heightStep);
        // points inside the contours - see StabilityAnalysisSettings.InteriorPoints - carry no inward normal
        bool interior = samples.Any(s => s.InwardX == 0 && s.InwardY == 0);
        triangles = Refine(positions, triangles, spacing, heightStep, detail, Progress, interior);
        Progress($"refined to {triangles.Count} triangles");
        var (points, normals, polys) = SplitAtSharpEdges(positions, triangles);
        Progress($"split at sharp edges: {points.Count} points");
        var (deflection, status) = Map(points, normals, samples, heights, spacing, layerStep, outlines, Progress, interior);
        Progress("mapped");
        return new MappedSurface(points, normals, polys, deflection, status);
    }

    // ---------------------------------------------------------------------------------------------------------
    // STL
    // ---------------------------------------------------------------------------------------------------------

    // The triangles of a binary or ASCII STL, with coincident vertices merged.
    private static (List<(double x, double y, double z)> positions, List<(int a, int b, int c)> triangles) ReadStl(string path)
    {
        var positions = new List<(double, double, double)>();
        var triangles = new List<(int, int, int)>();
        var index = new Dictionary<(float, float, float), int>();
        int Vertex(float x, float y, float z)
        {
            if (!index.TryGetValue((x, y, z), out int i))
            {
                index[(x, y, z)] = i = positions.Count;
                positions.Add((x, y, z));
            }
            return i;
        }
        void Add(int a, int b, int c)
        {
            if (a != b && b != c && c != a)
                triangles.Add((a, b, c));
        }

        var bytes = File.ReadAllBytes(path);
        uint count = bytes.Length >= 84 ? BitConverter.ToUInt32(bytes, 80) : 0;
        if (bytes.Length == 84 + 50L * count)
        {
            for (int t = 0; t < count; t++)
            {
                int o = 84 + 50 * t + 12; // past the facet normal, which is recomputed from the vertices
                int[] v = new int[3];
                for (int k = 0; k < 3; k++, o += 12)
                    v[k] = Vertex(BitConverter.ToSingle(bytes, o), BitConverter.ToSingle(bytes, o + 4), BitConverter.ToSingle(bytes, o + 8));
                Add(v[0], v[1], v[2]);
            }
            return (positions, triangles);
        }

        var corners = new List<int>(3);
        foreach (var line in File.ReadLines(path))
        {
            var parts = line.Trim().Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length == 4 && parts[0] == "vertex")
                corners.Add(Vertex(float.Parse(parts[1], CultureInfo.InvariantCulture), float.Parse(parts[2], CultureInfo.InvariantCulture),
                    float.Parse(parts[3], CultureInfo.InvariantCulture)));
            else if (parts.Length > 0 && parts[0] == "endfacet")
            {
                if (corners.Count == 3)
                    Add(corners[0], corners[1], corners[2]);
                corners.Clear();
            }
        }
        return (positions, triangles);
    }

    // ---------------------------------------------------------------------------------------------------------
    // Refinement
    // ---------------------------------------------------------------------------------------------------------

    /// <summary>
    /// Splits every edge of a face that carries results, where the results are more than stable, until it spans at
    /// most one contour spacing sideways and heightStep in height - (dz / heightStep)^2 + (dxy / spacing)^2 &lt;= 1.
    /// The analysis samples the surface every contour spacing along a layer and every analysed layer in height;
    /// resolving every analysed layer made 4.2 million triangles of a 58 000 triangle part, so the height step is
    /// DefaultHeightResolutionMm unless asked for otherwise. Even so, refining everywhere made 66 million triangles
    /// of a 2.8 million triangle build; but a wall that is stable all over shows 0 at every vertex however coarse its
    /// triangles, so only edges near a point that is not - see DetailCells - are split. Split edges are shared, and
    /// a triangle with one, two or three of them split becomes two, three or four, so the mesh stays closed. Faces
    /// facing straight up or down are only split where an edge they share with a wall is - those facing down as well
    /// where the analysis has points inside the contours, which they show.
    /// </summary>
    private static List<(int a, int b, int c)> Refine(List<(double x, double y, double z)> p, List<(int a, int b, int c)> triangles,
        double spacing, double heightStep, DetailCells detail, Action<string> progress, bool downFaces = false)
    {
        // An edge's length in steps of the analysis' sampling: contour spacings sideways, height steps up.
        double Steps(int a, int b) =>
            Sq((p[b].z - p[a].z) / heightStep) + (Sq(p[b].x - p[a].x) + Sq(p[b].y - p[a].y)) / (spacing * spacing);
        int LongestEdge(int a, int b, int c)
        {
            double ab = Steps(a, b), bc = Steps(b, c), ca = Steps(c, a);
            return ab >= bc && ab >= ca ? 0 : bc >= ca ? 1 : 2;
        }

        var tri = triangles.ToArray();
        var fresh = Enumerable.Repeat(true, tri.Length).ToArray(); // not yet checked whether it needs splitting
        for (int pass = 0; pass < MaxRefinementPasses; pass++)
        {
            var middle = new Dictionary<long, int>(EdgeKeyComparer.Instance);
            bool IsSplit(int a, int b) => middle.ContainsKey(EdgeKey(a, b));
            // The edges the scan found, in a fixed order so the same input always gives the same mesh.
            int SplitAll(IEnumerable<long> keys)
            {
                int added = 0;
                foreach (long key in keys.Distinct().OrderBy(k => k))
                {
                    if (middle.ContainsKey(key))
                        continue;
                    int a = (int)(key >> 32), b = (int)(uint)key;
                    middle[key] = p.Count;
                    p.Add(((p[a].x + p[b].x) / 2, (p[a].y + p[b].y) / 2, (p[a].z + p[b].z) / 2));
                    added++;
                }
                return added;
            }
            // Every triangle the scan looks at, in parallel, collecting edge keys; nothing is split meanwhile.
            List<long> Scan(Action<(int a, int b, int c), List<long>> look, Func<int, bool> include)
            {
                var found = new System.Collections.Concurrent.ConcurrentBag<List<long>>();
                System.Threading.Tasks.Parallel.For(0, tri.Length, () => new List<long>(),
                    (t, _, local) => { if (include(t)) look(tri[t], local); return local; }, local => found.Add(local));
                return found.SelectMany(l => l).ToList();
            }

            // The edges too long for the analysis' sampling, near results worth resolving. A triangle checked before
            // has not changed since, so only the new ones are looked at.
            SplitAll(Scan((t, found) =>
            {
                var n = Normal(p, t.a, t.b, t.c);
                if (FacesUpOrDown(n) && !(downFaces && n.Z < 0))
                    return;
                foreach (var (u, v) in new[] { (t.a, t.b), (t.b, t.c), (t.c, t.a) })
                    if (Steps(u, v) > 1 && detail.Near(p[u], p[v]))
                        found.Add(EdgeKey(u, v));
            }, t => fresh[t]));
            if (middle.Count == 0)
                break;

            // Longest-edge bisection: a triangle that is split at all is split across its longest edge too. Splitting
            // a triangle only where its neighbour needed it drew a line from that edge's middle to the far corner,
            // as long as the triangle itself, which the next pass split again: 1500 edges a pass, never ending, on a
            // 2.8 million triangle build. Halving the longest edge keeps the triangles' shapes, and that ends.
            while (SplitAll(Scan((t, found) =>
                   {
                       if (!IsSplit(t.a, t.b) && !IsSplit(t.b, t.c) && !IsSplit(t.c, t.a))
                           return;
                       var (u, v) = LongestEdge(t.a, t.b, t.c) switch { 0 => (t.a, t.b), 1 => (t.b, t.c), _ => (t.c, t.a) };
                       if (!IsSplit(u, v))
                           found.Add(EdgeKey(u, v));
                   }, _ => true)) > 0)
            {
            }

            // Each triangle into one, two, three or four, written in parallel to where its pieces go.
            var pieces = new int[tri.Length + 1];
            System.Threading.Tasks.Parallel.For(0, tri.Length, t =>
                pieces[t + 1] = 1 + (IsSplit(tri[t].a, tri[t].b) ? 1 : 0) + (IsSplit(tri[t].b, tri[t].c) ? 1 : 0) + (IsSplit(tri[t].c, tri[t].a) ? 1 : 0));
            for (int t = 0; t < tri.Length; t++)
                pieces[t + 1] += pieces[t];
            var next = new (int a, int b, int c)[pieces[tri.Length]];
            var nextFresh = new bool[next.Length];
            System.Threading.Tasks.Parallel.For(0, tri.Length, t =>
            {
                var tr = tri[t];
                int o = pieces[t];
                int mab = middle.TryGetValue(EdgeKey(tr.a, tr.b), out int m0) ? m0 : -1;
                int mbc = middle.TryGetValue(EdgeKey(tr.b, tr.c), out int m1) ? m1 : -1;
                int mca = middle.TryGetValue(EdgeKey(tr.c, tr.a), out int m2) ? m2 : -1;
                int splits = pieces[t + 1] - o - 1;
                if (splits == 0)
                {
                    next[o] = tr;
                    nextFresh[o] = false; // checked in this pass, and unchanged
                    return;
                }
                for (int k = o; k < pieces[t + 1]; k++)
                    nextFresh[k] = true;
                if (splits == 3)
                {
                    next[o] = (tr.a, mab, mca);
                    next[o + 1] = (mab, tr.b, mbc);
                    next[o + 2] = (mca, mbc, tr.c);
                    next[o + 3] = (mab, mbc, mca);
                    return;
                }
                // Turn the triangle so its first edge is split and, with two splits, its last one is not.
                int a = tr.a, b = tr.b, c = tr.c, x = mab, y = mbc;
                if (splits == 1 ? mbc >= 0 : mab < 0)
                    (a, b, c, x, y) = (tr.b, tr.c, tr.a, mbc, mca);
                else if (splits == 1 ? mca >= 0 : mbc < 0)
                    (a, b, c, x, y) = (tr.c, tr.a, tr.b, mca, mab);
                if (splits == 1)
                {
                    next[o] = (a, x, c);
                    next[o + 1] = (x, b, c);
                    return;
                }
                // ab and bc split, one of them the longest: halve the triangle across that one first
                next[o] = (x, b, y);
                if (LongestEdge(a, b, c) == 0)
                {
                    next[o + 1] = (a, x, c);
                    next[o + 2] = (x, y, c);
                }
                else
                {
                    next[o + 1] = (a, x, y);
                    next[o + 2] = (a, y, c);
                }
            });
            tri = next;
            fresh = nextFresh;
            progress($"refinement pass {pass + 1}: {middle.Count} edges split, {tri.Length} triangles");
        }
        return tri.ToList();
    }

    private static long EdgeKey(int a, int b) => a < b ? ((long)a << 32) | (uint)b : ((long)b << 32) | (uint)a;

    // A long hashes to its two halves XORed - for an edge key, its two vertex indices XORed. Vertices of one
    // triangle have neighbouring indices, so that put almost every edge into a few buckets: the refinement of a
    // 2.8 million triangle part ran for minutes without finishing its first pass. Fibonacci hashing spreads them.
    private sealed class EdgeKeyComparer : IEqualityComparer<long>
    {
        public static readonly EdgeKeyComparer Instance = new();
        public bool Equals(long a, long b) => a == b;
        public int GetHashCode(long key) => (int)(((ulong)key * 0x9E3779B97F4A7C15UL) >> 32);
    }

    /// <summary>
    /// Where the results show anything: the cells, one contour spacing wide and one height step tall, holding an
    /// analysed point that is not simply stable - one that deflects, is unsupported or was not evaluated. An edge
    /// passing through such a cell or one next to it is worth refining; one everywhere else is not.
    /// </summary>
    private sealed class DetailCells
    {
        private readonly HashSet<(int, int, int)> _cells = new();
        private readonly double _sideways, _height;

        public DetailCells(IReadOnlyList<Sample> samples, double sideways, double height)
        {
            _sideways = sideways;
            _height = height;
            foreach (var s in samples)
                if (s.Unsupported || double.IsNaN(s.Deflection) || s.Deflection != 0)
                    _cells.Add(Cell(s.X, s.Y, s.Z));
        }

        private (int, int, int) Cell(double x, double y, double z) =>
            ((int)Math.Floor(x / _sideways), (int)Math.Floor(y / _sideways), (int)Math.Floor(z / _height));

        // Every half cell along the edge, the cell there and the ones around it.
        public bool Near((double x, double y, double z) a, (double x, double y, double z) b)
        {
            double cells = Math.Sqrt(Sq((b.x - a.x) / _sideways) + Sq((b.y - a.y) / _sideways) + Sq((b.z - a.z) / _height));
            int steps = Math.Max(1, (int)Math.Ceiling(2 * cells));
            for (int k = 0; k <= steps; k++)
            {
                double t = (double)k / steps;
                var (cx, cy, cz) = Cell(a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z));
                for (int dx = -1; dx <= 1; dx++)
                    for (int dy = -1; dy <= 1; dy++)
                        for (int dz = -1; dz <= 1; dz++)
                            if (_cells.Contains((cx + dx, cy + dy, cz + dz)))
                                return true;
            }
            return false;
        }
    }

    // ---------------------------------------------------------------------------------------------------------
    // Vertices per smooth patch
    // ---------------------------------------------------------------------------------------------------------

    /// <summary>
    /// Gives every vertex one copy per group of its triangles that meet smoothly - no two normals of a group
    /// further apart than the feature angle - with the area-weighted normal of that group. Along a sharp edge the
    /// faces on either side then have vertices of their own.
    /// </summary>
    private static (List<(double x, double y, double z)> points, List<(double x, double y, double z)> normals, List<(int a, int b, int c)> polys)
        SplitAtSharpEdges(List<(double x, double y, double z)> p, List<(int a, int b, int c)> triangles)
    {
        double cosFeature = Math.Cos(FeatureAngleDeg * Math.PI / 180);
        int nt = triangles.Count;
        var faceNormal = new Vector[nt];
        System.Threading.Tasks.Parallel.For(0, nt, t => faceNormal[t] = Normal(p, triangles[t].a, triangles[t].b, triangles[t].c));

        // The corners at every vertex, as one flat list: those of vertex v from start[v] to start[v + 1].
        var start = new int[p.Count + 1];
        foreach (var (a, b, c) in triangles)
        {
            start[a + 1]++;
            start[b + 1]++;
            start[c + 1]++;
        }
        for (int v = 0; v < p.Count; v++)
            start[v + 1] += start[v];
        var cornersAt = new int[3 * nt]; // 3 t + k: corner k of triangle t
        var fill = (int[])start.Clone();
        for (int t = 0; t < nt; t++)
        {
            cornersAt[fill[triangles[t].a]++] = 3 * t;
            cornersAt[fill[triangles[t].b]++] = 3 * t + 1;
            cornersAt[fill[triangles[t].c]++] = 3 * t + 2;
        }

        var points = new List<(double, double, double)>(p.Count);
        var normals = new List<(double, double, double)>(p.Count);
        var corner = new int[3 * nt];
        var seeds = new List<Vector>();
        var sums = new List<Vector>();
        var groupOf = new List<int>();
        for (int v = 0; v < p.Count; v++)
        {
            seeds.Clear();
            sums.Clear();
            groupOf.Clear();
            for (int c = start[v]; c < start[v + 1]; c++)
            {
                var n = faceNormal[cornersAt[c] / 3];
                var unit = n.Unit();
                int g = seeds.FindIndex(x => x.Dot(unit) >= cosFeature);
                if (g < 0)
                {
                    g = seeds.Count;
                    seeds.Add(unit);
                    sums.Add(n);
                }
                else
                    sums[g] += n;
                groupOf.Add(g);
            }
            int first = points.Count;
            for (int g = 0; g < seeds.Count; g++)
            {
                points.Add(p[v]);
                var u = sums[g].Length() > 0 ? sums[g].Unit() : seeds[g];
                normals.Add((u.X, u.Y, u.Z));
            }
            for (int c = start[v]; c < start[v + 1]; c++)
                corner[cornersAt[c]] = first + groupOf[c - start[v]];
        }

        var polys = new List<(int, int, int)>(nt);
        for (int t = 0; t < nt; t++)
            polys.Add((corner[3 * t], corner[3 * t + 1], corner[3 * t + 2]));
        return (points, normals, polys);
    }

    // ---------------------------------------------------------------------------------------------------------
    // Mapping
    // ---------------------------------------------------------------------------------------------------------

    private static (float[] deflection, Status[] status) Map(List<(double x, double y, double z)> points,
        List<(double x, double y, double z)> normals, IReadOnlyList<Sample> samples, double[] heights, double spacing, double layerStep,
        LayerOutlines? outlines, Action<string> progress, bool interior = false)
    {
        var layerOf = new Dictionary<double, int>();
        for (int i = 0; i < heights.Length; i++)
            layerOf[heights[i]] = i;
        var grids = new Dictionary<(int, int), List<int>>[heights.Length];
        for (int i = 0; i < heights.Length; i++)
            grids[i] = new Dictionary<(int, int), List<int>>();
        (int, int) Cell(double x, double y) => ((int)Math.Floor(x / spacing), (int)Math.Floor(y / spacing));
        for (int s = 0; s < samples.Count; s++)
        {
            var grid = grids[layerOf[samples[s].Z]];
            var cell = Cell(samples[s].X, samples[s].Y);
            if (!grid.TryGetValue(cell, out var list))
                grid[cell] = list = new List<int>();
            list.Add(s);
        }

        // The nearest point of layer i facing the way (dx, dy) does - whichever way it faces for (0, 0) - within
        // reach of (x, y), or -1. On a face tilted only just off horizontal the reach runs to hundreds of mm; the
        // search then walks the cells the layer has rather than every cell of the box.
        int Nearest(int i, double x, double y, double dx, double dy, double reach)
        {
            int best = -1;
            double bestSq = reach * reach;
            bool facing = dx != 0 || dy != 0;
            void Consider(List<int> list)
            {
                foreach (int s in list)
                {
                    var q = samples[s];
                    if (facing && q.InwardX * dx + q.InwardY * dy >= 0 && (q.InwardX != 0 || q.InwardY != 0))
                        continue; // its contour faces the other way
                    double dSq = Sq(q.X - x) + Sq(q.Y - y);
                    if (dSq <= bestSq)
                    {
                        bestSq = dSq;
                        best = s;
                    }
                }
            }
            var (cx0, cy0) = Cell(x - reach, y - reach);
            var (cx1, cy1) = Cell(x + reach, y + reach);
            if ((double)(cx1 - cx0 + 1) * (cy1 - cy0 + 1) > grids[i].Count)
            {
                foreach (var list in grids[i].Values)
                    Consider(list);
                return best;
            }
            for (int cx = cx0; cx <= cx1; cx++)
                for (int cy = cy0; cy <= cy1; cy++)
                    if (grids[i].TryGetValue((cx, cy), out var list))
                        Consider(list);
            return best;
        }

        // A layer speaks for the surface one analysed step around it - and the first one for the part's bottom,
        // between it and the plate, which no analysed layer lies under.
        double window = Math.Max(layerStep, heights[0]);

        var deflection = new float[points.Count];
        var status = new Status[points.Count];
        int done = 0, tenth = Math.Max(1, points.Count / 10);
        System.Threading.Tasks.Parallel.For(0, points.Count, v =>
        {
            if (System.Threading.Interlocked.Increment(ref done) % tenth == 0)
                progress($"mapping {100L * done / points.Count}%");
            deflection[v] = float.NaN;
            var (x, y, z) = points[v];
            var (nx, ny, nz) = normals[v];
            double nxy = Math.Sqrt(nx * nx + ny * ny);
            if (nxy < HorizontalTolerance)
            {
                // A face looking straight down lies along no contour; with points inside the contours it shows the
                // nearest point of the analysed layer its material first reaches, within one spacing.
                if (!interior || nz >= 0)
                    return;
                int first = Array.BinarySearch(heights, z - 1e-6);
                first = first >= 0 ? first : ~first;
                if (first >= heights.Length || heights[first] - z > window)
                    return;
                int below = Nearest(first, x, y, 0, 0, spacing);
                if (below < 0)
                    return;
                status[v] = StatusOf(samples[below]);
                if (status[v] != Status.NotEvaluated)
                    deflection[v] = (float)samples[below].Deflection;
                return;
            }

            // the analysed layers at or below and above
            int above = Array.BinarySearch(heights, z);
            above = above >= 0 ? above + 1 : ~above;
            var found = new List<(int sample, double dz)>(2);
            int nearest = -1; // the nearer of them within the window
            foreach (int i in new[] { above - 1, above })
            {
                if (i < 0 || i >= heights.Length || Math.Abs(heights[i] - z) > window)
                    continue;
                if (nearest < 0 || Math.Abs(heights[i] - z) < Math.Abs(heights[nearest] - z))
                    nearest = i;
                // how far the surface runs sideways between the vertex and that layer
                double sideways = Math.Abs(heights[i] - z) * Math.Abs(nz) / nxy;
                int s = Nearest(i, x, y, nx / nxy, ny / nxy, spacing + sideways);
                if (s >= 0)
                    found.Add((s, Math.Abs(heights[i] - z)));
            }
            if (found.Count == 0)
            {
                // No contour runs along this face. Where the slice holds material in front of it as well, it lies
                // inside the part - where two shells of the STL touch, both their faces do - and shows the
                // material's nearest analysed point, whichever way that faces.
                if (outlines == null || nearest < 0)
                    return;
                double run = Math.Abs(outlines.NearestHeight(z) - z) * Math.Abs(nz) / nxy + MaterialProbeMm;
                if (!outlines.HasMaterial(z, x + run * nx / nxy, y + run * ny / nxy))
                    return;
                status[v] = Status.Internal;
                int around = -1;
                for (double reach = spacing; around < 0; reach *= 2)
                    around = Nearest(nearest, x, y, 0, 0, reach);
                if (StatusOf(samples[around]) != Status.NotEvaluated)
                    deflection[v] = (float)samples[around].Deflection;
                return;
            }

            var nearer = found.MinBy(f => f.dz);
            status[v] = StatusOf(samples[nearer.sample]);
            if (status[v] == Status.Unsupported)
                deflection[v] = (float)samples[nearer.sample].Deflection;
            if (status[v] != Status.Analysed)
                return;
            if (found.Count == 2 && found.All(f => StatusOf(samples[f.sample]) == Status.Analysed))
            {
                double w = found[0].dz / (found[0].dz + found[1].dz);
                deflection[v] = (float)((1 - w) * samples[found[0].sample].Deflection + w * samples[found[1].sample].Deflection);
            }
            else
                deflection[v] = (float)samples[nearer.sample].Deflection;
        });
        for (int v = 0; v < points.Count; v++)
            if (status[v] == Status.NoData)
                deflection[v] = 0;
        return (deflection, status);
    }

    private static Status StatusOf(Sample s) =>
        s.Unsupported ? Status.Unsupported : double.IsNaN(s.Deflection) ? Status.NotEvaluated : Status.Analysed;

    private static List<Sample> ReadCsv(string path)
    {
        var samples = new List<Sample>();
        using var reader = new StreamReader(path);
        var header = reader.ReadLine()?.Split(',') ?? Array.Empty<string>();
        int Column(string name) => Array.IndexOf(header, name);
        int x = Column("CenterX"), y = Column("CenterY"), z = Column("CenterZ"), d = Column("ZDeformation"),
            u = Column("Unsupported"), ix = Column("InwardNormalX"), iy = Column("InwardNormalY");
        if (x < 0 || y < 0 || z < 0 || d < 0)
            throw new InvalidDataException($"{path} is not a wholeJob.csv: CenterX, CenterY, CenterZ and ZDeformation are needed.");
        double Number(string[] c, int k) => k >= 0 && k < c.Length && c[k].Length > 0 ? double.Parse(c[k], CultureInfo.InvariantCulture) : 0;
        string? line;
        while ((line = reader.ReadLine()) != null)
        {
            if (line.Length == 0)
                continue;
            var c = line.Split(',');
            if (c[0] == header[0])
                continue; // a header repeated where an earlier run appended
            samples.Add(new Sample(Number(c, x), Number(c, y), Number(c, z), double.Parse(c[d], CultureInfo.InvariantCulture),
                u >= 0 && bool.Parse(c[u]), Number(c, ix), Number(c, iy)));
        }
        return samples;
    }

    // ---------------------------------------------------------------------------------------------------------
    // VTK XML polydata, raw binary appended
    // ---------------------------------------------------------------------------------------------------------

    private static void WriteVtp(string path, MappedSurface surface)
    {
        var (points, normals, polys, deflection, status) = surface;
        long n = points.Count, m = polys.Count;
        // The appended blocks in the order the arrays are listed, each a byte count and then the bytes.
        long[] sizes = { 4 * n, 4 * n, 12 * n, 12 * n, 12 * m, 4 * m, 4 * m };
        var offsets = new long[sizes.Length];
        for (int k = 1; k < sizes.Length; k++)
            offsets[k] = offsets[k - 1] + 8 + sizes[k - 1];

        var xml = new StringBuilder();
        xml.AppendLine("<?xml version=\"1.0\"?>");
        xml.AppendLine("<VTKFile type=\"PolyData\" version=\"1.0\" byte_order=\"LittleEndian\" header_type=\"UInt64\">");
        xml.AppendLine("  <PolyData>");
        xml.AppendLine($"    <Piece NumberOfPoints=\"{n}\" NumberOfVerts=\"0\" NumberOfLines=\"0\" NumberOfStrips=\"0\" NumberOfPolys=\"{m}\">");
        xml.AppendLine("      <PointData Scalars=\"Deflection\" Normals=\"Normals\">");
        xml.AppendLine($"        <DataArray type=\"Float32\" Name=\"Deflection\" format=\"appended\" offset=\"{offsets[0]}\"/>");
        xml.AppendLine($"        <DataArray type=\"Int32\" Name=\"Status\" format=\"appended\" offset=\"{offsets[1]}\"/>");
        xml.AppendLine($"        <DataArray type=\"Float32\" Name=\"Normals\" NumberOfComponents=\"3\" format=\"appended\" offset=\"{offsets[2]}\"/>");
        xml.AppendLine("      </PointData>");
        xml.AppendLine("      <CellData Scalars=\"OverhangAngle\">");
        xml.AppendLine($"        <DataArray type=\"Float32\" Name=\"OverhangAngle\" format=\"appended\" offset=\"{offsets[6]}\"/>");
        xml.AppendLine("      </CellData>");
        xml.AppendLine("      <Points>");
        xml.AppendLine($"        <DataArray type=\"Float32\" NumberOfComponents=\"3\" format=\"appended\" offset=\"{offsets[3]}\"/>");
        xml.AppendLine("      </Points>");
        xml.AppendLine("      <Polys>");
        xml.AppendLine($"        <DataArray type=\"Int32\" Name=\"connectivity\" format=\"appended\" offset=\"{offsets[4]}\"/>");
        xml.AppendLine($"        <DataArray type=\"Int32\" Name=\"offsets\" format=\"appended\" offset=\"{offsets[5]}\"/>");
        xml.AppendLine("      </Polys>");
        xml.AppendLine("    </Piece>");
        xml.AppendLine("  </PolyData>");
        xml.Append("  <AppendedData encoding=\"raw\">\n   _");

        var directory = Path.GetDirectoryName(path);
        if (!string.IsNullOrWhiteSpace(directory))
            Directory.CreateDirectory(directory);
        using var file = new BufferedStream(File.Create(path), 1 << 20);
        using var w = new BinaryWriter(file);
        w.Write(Encoding.ASCII.GetBytes(xml.ToString()));
        w.Write((ulong)sizes[0]);
        foreach (var f in deflection) w.Write(f);
        w.Write((ulong)sizes[1]);
        foreach (var st in status) w.Write((int)st);
        w.Write((ulong)sizes[2]);
        foreach (var (x, y, z) in normals) { w.Write((float)x); w.Write((float)y); w.Write((float)z); }
        w.Write((ulong)sizes[3]);
        foreach (var (x, y, z) in points) { w.Write((float)x); w.Write((float)y); w.Write((float)z); }
        w.Write((ulong)sizes[4]);
        foreach (var (a, b, c) in polys) { w.Write(a); w.Write(b); w.Write(c); }
        w.Write((ulong)sizes[5]);
        for (int k = 1; k <= m; k++) w.Write(3 * k);
        w.Write((ulong)sizes[6]);
        foreach (var (a, b, c) in polys) w.Write((float)OverhangAngleDeg(Normal(points, a, b, c)));
        w.Write(Encoding.ASCII.GetBytes("\n  </AppendedData>\n</VTKFile>\n"));
    }

    // ---------------------------------------------------------------------------------------------------------
    // Geometry
    // ---------------------------------------------------------------------------------------------------------

    private readonly record struct Vector(double X, double Y, double Z)
    {
        public static Vector operator +(Vector a, Vector b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public double Dot(Vector o) => X * o.X + Y * o.Y + Z * o.Z;
        public double Length() => Math.Sqrt(Dot(this));
        public Vector Unit() { double l = Length(); return l > 0 ? new(X / l, Y / l, Z / l) : this; }
    }

    // The triangle's normal, as long as twice its area.
    private static Vector Normal(List<(double x, double y, double z)> p, int a, int b, int c)
    {
        double ux = p[b].x - p[a].x, uy = p[b].y - p[a].y, uz = p[b].z - p[a].z;
        double vx = p[c].x - p[a].x, vy = p[c].y - p[a].y, vz = p[c].z - p[a].z;
        return new Vector(uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx);
    }

    /// <summary>
    /// A face's overhang angle, in degrees from horizontal: 0 for a flat down-facing face, 45 at the self-supporting
    /// limit the analysis skips points from, 90 for a vertical wall. NaN for a face looking up, which overhangs nothing.
    /// A wall leaning up by no more than the STL's single precision is still a wall.
    /// </summary>
    public static double OverhangAngleDeg(double nx, double ny, double nz)
    {
        double length = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        if (length == 0 || nz > HorizontalTolerance * length)
            return double.NaN;
        return Math.Acos(Math.Min(1, -nz / length)) * 180 / Math.PI;
    }

    private static double OverhangAngleDeg(Vector n) => OverhangAngleDeg(n.X, n.Y, n.Z);

    private static bool FacesUpOrDown(Vector n)
    {
        double length = n.Length();
        return length == 0 || Math.Sqrt(n.X * n.X + n.Y * n.Y) < HorizontalTolerance * length;
    }

    private static double Sq(double v) => v * v;
}
