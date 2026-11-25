using System.Globalization;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// SurfaceExporter: the analysed contour points painted onto a 10 x 10 x 5mm box, analysed every 1mm in height.
    /// </summary>
    [TestFixture]
    public class SurfaceExporterTests
    {
        [Test]
        public void TheResultsArePaintedOntoTheWallsTheyWereFoundOn()
        {
            var samples = new List<SurfaceExporter.Sample>();
            for (int z = 1; z <= 4; z++)
                for (double t = 0.5; t < 10; t++)
                {
                    // the wall facing +x deflects 0.01 per mm of height; the other three not at all
                    samples.Add(new SurfaceExporter.Sample(10, t, z, 0.01 * z, false, -1, 0));
                    samples.Add(new SurfaceExporter.Sample(0, t, z, 0, false, 1, 0));
                    samples.Add(new SurfaceExporter.Sample(t, 0, z, 0, false, 0, 1));
                    samples.Add(new SurfaceExporter.Sample(t, 10, z, 0, false, 0, -1));
                    // the far face of a wall 0.3mm thick behind the +x face: nearer than its own points, facing away
                    samples.Add(new SurfaceExporter.Sample(9.7, t, z, 1, false, 1, 0));
                }

            var surface = SurfaceExporter.MapOntoStl(WriteBox(), samples, new SurfaceExporter.LayerOutlines(BoxLayers()));

            var wallHeights = new HashSet<double>();
            for (int v = 0; v < surface.Points.Count; v++)
            {
                var (x, y, z) = surface.Points[v];
                var n = surface.Normals[v];
                if (n.z > 0.99)
                {
                    Assert.That(surface.Status[v], Is.EqualTo(SurfaceExporter.Status.NoData), "the top face lies along no contour");
                    Assert.That(surface.Deflection[v], Is.EqualTo(0), "no data shows 0, not NaN");
                }
                else if (n.x > 0.99)
                {
                    wallHeights.Add(z);
                    if (z < 1 || z > 4)
                        continue;
                    Assert.That(surface.Status[v], Is.EqualTo(SurfaceExporter.Status.Analysed));
                    Assert.That(surface.Deflection[v], Is.EqualTo(0.01 * z).Within(1e-6), $"at ({x}, {y}, {z})");
                }
                else if (n.y < -0.99 && z >= 1 && z <= 4)
                    Assert.That(surface.Deflection[v], Is.EqualTo(0).Within(1e-9));
            }
            // the wall's two triangles, refined to at most one analysed layer in height: 0 to 5mm in 1mm steps at least
            Assert.That(wallHeights.Count, Is.GreaterThanOrEqualTo(6));

            // Refined without cracks: every edge, by position, is shared by exactly two triangles.
            var edges = new Dictionary<string, int>();
            string Key((double x, double y, double z) p) => string.Format(CultureInfo.InvariantCulture, "{0:F6},{1:F6},{2:F6}", p.x, p.y, p.z);
            foreach (var (a, b, c) in surface.Polys)
                foreach (var (p, q) in new[] { (a, b), (b, c), (c, a) })
                {
                    string kp = Key(surface.Points[p]), kq = Key(surface.Points[q]);
                    string edge = string.CompareOrdinal(kp, kq) < 0 ? kp + "|" + kq : kq + "|" + kp;
                    edges[edge] = edges.GetValueOrDefault(edge) + 1;
                }
            Assert.That(edges.Values.All(count => count == 2), Is.True);
        }

        [Test]
        public void FacesWhereTwoShellsTouchLieInsideThePart()
        {
            // a 4 x 6 x 4mm block standing against the box's +x wall, both closed shells: the box's wall behind the
            // block and the block's face against it lie inside the part, which the slices fill as one outline
            (double x, double y)[] union = { (0, 0), (10, 0), (10, 2), (14, 2), (14, 8), (10, 8), (10, 10), (0, 10) };
            (double x, double y)[] box = { (0, 0), (10, 0), (10, 10), (0, 10) };
            bool InBlock(double z) => z > 0.5 && z < 4.5;
            var samples = new List<SurfaceExporter.Sample>();
            for (int z = 1; z <= 4; z++)
                for (int k = 0; k < union.Length; k++)
                {
                    var (a, b) = (union[k], union[(k + 1) % union.Length]);
                    double length = Math.Sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y));
                    double ix = -(b.y - a.y) / length, iy = (b.x - a.x) / length; // left of an anticlockwise outline
                    for (double t = 0.5; t < length; t++)
                        samples.Add(new SurfaceExporter.Sample(a.x + t / length * (b.x - a.x), a.y + t / length * (b.y - a.y), z,
                            0.01, false, ix, iy));
                }
            var layers = Enumerable.Range(0, 50).Select(k => 0.05 + 0.1 * k).Select(h => new PolylineLayer
            {
                Height = h,
                Polylines = new[] { new Polyline2D { Points = (InBlock(h) ? union : box).Select(p => new Point2D(p.x, p.y)).ToArray() } },
            }).ToList();

            var stl = WriteStl("SurfaceExporterTests_touching.stl", Box(0, 10, 0, 10, 0, 5), Box(10, 14, 2, 8, 0.5, 4.5));
            var surface = SurfaceExporter.MapOntoStl(stl, samples, new SurfaceExporter.LayerOutlines(layers));

            int inside = 0;
            for (int v = 0; v < surface.Points.Count; v++)
            {
                var (x, y, z) = surface.Points[v];
                var n = surface.Normals[v];
                if (z < 1 || z > 4 || Math.Abs(n.z) > 0.01)
                    continue;
                bool behindBlock = Math.Abs(x - 10) < 1e-6 && y > 3.5 && y < 6.5;
                if (behindBlock || (Math.Abs(x - 10) < 1e-6 && n.x < -0.99))
                {
                    // the box's wall behind the block, and all of the block's face against it
                    Assert.That(surface.Status[v], Is.EqualTo(SurfaceExporter.Status.Internal), $"at ({x}, {y}, {z}) facing {n}");
                    Assert.That(surface.Deflection[v], Is.EqualTo(0.01).Within(1e-6), "the material's value");
                    inside++;
                }
                else if (Math.Abs(x - 14) < 1e-6 || Math.Abs(x) < 1e-6)
                    Assert.That(surface.Status[v], Is.EqualTo(SurfaceExporter.Status.Analysed), $"at ({x}, {y}, {z})");
            }
            Assert.That(inside, Is.GreaterThan(10));
        }

        [Test]
        public void TheOverhangAngleRunsFromAFlatUndersideToAWall()
        {
            Assert.That(SurfaceExporter.OverhangAngleDeg(0, 0, -1), Is.EqualTo(0).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(1, 0, -1), Is.EqualTo(45).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(0, 1, 0), Is.EqualTo(90).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(1, 0, 1), Is.NaN, "a face looking up overhangs nothing");
        }

        // A closed 10 x 10 x 5mm box as an ASCII STL.
        private static string WriteBox() => WriteStl("SurfaceExporterTests_box.stl", Box(0, 10, 0, 10, 0, 5));

        // The box's slices, every 0.1mm.
        private static List<PolylineLayer> BoxLayers() => Enumerable.Range(0, 50).Select(k => new PolylineLayer
        {
            Height = 0.05 + 0.1 * k,
            Polylines = new[] { new Polyline2D { Points = new[] { new Point2D(0, 0), new Point2D(10, 0), new Point2D(10, 10), new Point2D(0, 10) } } },
        }).ToList();

        // A box's triangles, anticlockwise seen from outside.
        private static double[][][] Box(double x0, double x1, double y0, double y1, double z0, double z1)
        {
            double[][] c =
            {
                new[] { x0, y0, z0 }, new[] { x1, y0, z0 }, new[] { x1, y1, z0 }, new[] { x0, y1, z0 },
                new[] { x0, y0, z1 }, new[] { x1, y0, z1 }, new[] { x1, y1, z1 }, new[] { x0, y1, z1 },
            };
            int[][] faces =
            {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 }, new[] { 1, 2, 6, 5 }, new[] { 2, 3, 7, 6 }, new[] { 3, 0, 4, 7 },
            };
            return faces.SelectMany(f => new[] { new[] { c[f[0]], c[f[1]], c[f[2]] }, new[] { c[f[0]], c[f[2]], c[f[3]] } }).ToArray();
        }

        // The shells' triangles as one ASCII STL in the temp folder.
        private static string WriteStl(string name, params double[][][][] shells)
        {
            var stl = new System.Text.StringBuilder("solid part\n");
            foreach (var tri in shells.SelectMany(s => s))
            {
                stl.Append("facet normal 0 0 0\n outer loop\n");
                foreach (var p in tri)
                    stl.Append(string.Format(CultureInfo.InvariantCulture, "  vertex {0} {1} {2}\n", p[0], p[1], p[2]));
                stl.Append(" endloop\nendfacet\n");
            }
            stl.Append("endsolid part\n");
            string path = Path.Combine(Path.GetTempPath(), name);
            File.WriteAllText(path, stl.ToString());
            return path;
        }
    }
}
