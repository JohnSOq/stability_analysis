using System.Reflection;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// Points inside the contour where the top layer's area is new - see StabilityAnalysisSettings.InteriorPoints. The
    /// part: two pillars 5mm by 10mm, 10mm tall and 20mm apart, under a plate 30mm by 10mm and 1mm thick - a bridge. Its
    /// first layer, at z 10.02, is an analysed one; the analysed layer before it holds the pillars alone, so the whole
    /// gap between them is new there.
    /// </summary>
    [TestFixture]
    public class InteriorPointsTests
    {
        // the bridge's first layer: the 334th slice at 0.03mm, an analysed one at the 0.1mm analysis step
        private const int BridgeLayer = 333;

        private static List<LayerStabilityAnalysisResult> Analyse(bool interior)
        {
            string job = Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!,
                "TestData", "Components", "bridge_20mm_y10mm.cli");
            string export = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(export);
            try
            {
                var settings = Analysed.ReferenceSettings();
                settings.InteriorPoints = interior;
                return new ParallelStabilityAnalyser().ComputeStability(CliImporter.Import(job).Layers, settings, export);
            }
            finally
            {
                try { Directory.Delete(export, true); } catch { /* best effort */ }
            }
        }

        private static bool Interior(SegmentStability s) => s.InwardNormal.X == 0 && s.InwardNormal.Y == 0;

        [Test]
        public void WithoutThemOnlyTheContourIsAnalysed()
        {
            var results = Analyse(interior: false);
            Assert.That(results.Where(r => r != null).SelectMany(r => r.Stabilies).Count(Interior), Is.Zero);
        }

        [Test]
        public void ABridgesFirstLayerIsAnalysedInsideItsContour()
        {
            var results = Analyse(interior: true);
            var layers = results.Select((r, i) => (r, i)).Where(t => t.r != null && t.r.Stabilies.Any(Interior)).Select(t => t.i).ToList();
            Assert.That(layers, Is.EqualTo(new[] { BridgeLayer }), "only the layer the gap is new in");

            var bridge = results[BridgeLayer].Stabilies;
            var inside = bridge.Where(Interior).ToList();
            var contour = bridge.Where(s => !Interior(s)).ToList();
            // the gap x 5..25 on a 1mm grid, 0.75mm clear of the contour points along y 0 and 10: y 1..9
            Assert.That(inside.Count, Is.InRange(150, 230), "about one point per mm2 of the gap");
            foreach (var s in inside)
            {
                Assert.That(s.Center.X, Is.EqualTo(Math.Round(s.Center.X)).Within(1e-6), "on the world grid");
                Assert.That(s.Center.Y, Is.EqualTo(Math.Round(s.Center.Y)).Within(1e-6), "on the world grid");
                Assert.That(s.Center.X, Is.InRange(5 - 1e-6, 25 + 1e-6), "in the gap");
                double clearance = contour.Min(c => Math.Sqrt(Math.Pow(c.Center.X - s.Center.X, 2) + Math.Pow(c.Center.Y - s.Center.Y, 2)));
                Assert.That(clearance, Is.GreaterThanOrEqualTo(0.75 - 1e-6), "clear of the contour points");
                Assert.That(s.Stability.Unsupported, Is.False);
                Assert.That(double.IsFinite(s.Stability.ZDeformation), Is.True);
            }

            double At(double x, double y) => inside.Single(s => Math.Abs(s.Center.X - x) < 1e-6 && Math.Abs(s.Center.Y - y) < 1e-6).Stability.ZDeformation;
            // beside a pillar it deflects least; the middle of the span is not the most: there two cantilevers as long as
            // each other, on either side, hold its tilt together (2026-11-04: 0.036 at x 6, 0.208 at x 9, 0.092 at x 15)
            for (int x = 7; x <= 23; x++)
                Assert.That(At(x, 5), Is.GreaterThan(At(6, 5)), $"beside the pillar it deflects least, x {x}");
            for (int x = 6; x < 15; x++)
                Assert.That(At(x, 5), Is.EqualTo(At(30 - x, 5)).Within(5).Percent, $"the bridge is symmetric at x {x}");
        }

        [Test]
        public void ARingInsideAnothersHoleHasNoNewAreaAboveItsFirstLayer()
        {
            // square rings: 0..30 with a hole 2..28, inside it 3..27 with a hole 5..25; 1.5mm tall, walls straight up. A
            // region gets the holes whose first path holds them, so the inner ring's hole sits in the outer ring's region.
            string dir = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(dir);
            try
            {
                string Square(double a, double b, bool hole)
                {
                    var p = new[] { (a, a), (b, a), (b, b), (a, b), (a, a) };
                    if (hole) Array.Reverse(p);
                    return $"$$POLYLINE/1,{(hole ? 0 : 1)},5," + string.Join(",", p.Select(q => $"{q.Item1 * 10000:0},{q.Item2 * 10000:0}"));
                }
                var lines = new List<string> { "$$HEADERSTART", "$$ASCII", "$$UNITS/0.000100", "$$VERSION/200", "$$LABEL/1,rings",
                    "$$DIMENSION/0,0,0,300000,300000,15000", "$$LAYERS/50", "$$HEADEREND", "$$GEOMETRYSTART" };
                for (int k = 1; k <= 50; k++)
                    lines.AddRange(new[] { $"$$LAYER/{k * 300}", Square(0, 30, false), Square(2, 28, true), Square(3, 27, false), Square(5, 25, true) });
                lines.Add("$$GEOMETRYEND");
                string job = Path.Combine(dir, "rings.cli");
                File.WriteAllLines(job, lines);

                var settings = Analysed.ReferenceSettings();
                settings.InteriorPoints = true;
                var results = new ParallelStabilityAnalyser().ComputeStability(CliImporter.Import(job).Layers, settings, dir);
                var withInterior = results.Select((r, i) => (r, i)).Where(t => t.r != null && t.r.Stabilies.Any(Interior)).Select(t => t.i).ToList();
                Assert.That(withInterior.Where(i => i > 0), Is.Empty, "nothing is new above the first layer");
            }
            finally
            {
                try { Directory.Delete(dir, true); } catch { /* best effort */ }
            }
        }
    }
}
