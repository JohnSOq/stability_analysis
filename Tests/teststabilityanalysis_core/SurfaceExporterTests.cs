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

            var surface = SurfaceExporter.MapOntoStl(WriteBox(), samples);

            var wallHeights = new HashSet<double>();
            for (int v = 0; v < surface.Points.Count; v++)
            {
                var (x, y, z) = surface.Points[v];
                var n = surface.Normals[v];
                if (n.z > 0.99)
                    Assert.That(surface.Status[v], Is.EqualTo(SurfaceExporter.Status.NoData), "the top face lies along no contour");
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
        public void TheOverhangAngleRunsFromAFlatUndersideToAWall()
        {
            Assert.That(SurfaceExporter.OverhangAngleDeg(0, 0, -1), Is.EqualTo(0).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(1, 0, -1), Is.EqualTo(45).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(0, 1, 0), Is.EqualTo(90).Within(1e-9));
            Assert.That(SurfaceExporter.OverhangAngleDeg(1, 0, 1), Is.NaN, "a face looking up overhangs nothing");
        }

        // A closed box, its triangles anticlockwise seen from outside, as an ASCII STL.
        private static string WriteBox()
        {
            double[][] c =
            {
                new double[] { 0, 0, 0 }, new double[] { 10, 0, 0 }, new double[] { 10, 10, 0 }, new double[] { 0, 10, 0 },
                new double[] { 0, 0, 5 }, new double[] { 10, 0, 5 }, new double[] { 10, 10, 5 }, new double[] { 0, 10, 5 },
            };
            int[][] faces =
            {
                new[] { 0, 3, 2, 1 }, new[] { 4, 5, 6, 7 }, new[] { 0, 1, 5, 4 }, new[] { 1, 2, 6, 5 }, new[] { 2, 3, 7, 6 }, new[] { 3, 0, 4, 7 },
            };
            var stl = new System.Text.StringBuilder("solid box\n");
            foreach (var f in faces)
                foreach (var tri in new[] { new[] { f[0], f[1], f[2] }, new[] { f[0], f[2], f[3] } })
                {
                    stl.Append("facet normal 0 0 0\n outer loop\n");
                    foreach (int k in tri)
                        stl.Append(string.Format(CultureInfo.InvariantCulture, "  vertex {0} {1} {2}\n", c[k][0], c[k][1], c[k][2]));
                    stl.Append(" endloop\nendfacet\n");
                }
            stl.Append("endsolid box\n");
            string path = Path.Combine(Path.GetTempPath(), "SurfaceExporterTests_box.stl");
            File.WriteAllText(path, stl.ToString());
            return path;
        }
    }
}
