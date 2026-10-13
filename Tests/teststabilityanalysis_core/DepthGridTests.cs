using System.Reflection;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// StabilityAnalysisType.DepthGrid: it reproduces the polygon caster, and it marks the points of a region that
    /// nothing joins to the build plate yet as unsupported, with -1 in place of a deflection.
    /// </summary>
    [TestFixture]
    public class DepthGridTests
    {
        private const double LayerMm = 0.03;
        private const double WidthMm = 2.0;

        private static StabilityAnalysisSettings Settings(StabilityAnalysisType type)
        {
            var process = new ProcessParameters { PowderMeltPoolDepth = 0.3, SolidMeltPoolDepths = 0.1, totalShrinkage = 0.013 };
            return new StabilityAnalysisSettings(midDeformationScale: 1, process, anchorDistanceCapMm: 1000.0, 0.1, 30, 100, type)
            {
                RayCount = 40,
                SanitizeLayerGeometry = false,
                // the casting is compared here; anchor paths are the grid's alone
                AnchorPath = AnchorPathMode.Off
            };
        }

        private static List<LayerStabilityAnalysisResult> Run(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisType type)
        {
            string exportFolder = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(exportFolder);
            try
            {
                return new ParallelStabilityAnalyser().ComputeStability(layers, Settings(type), exportFolder);
            }
            finally
            {
                try { Directory.Delete(exportFolder, true); } catch { /* best effort */ }
            }
        }

        [TestCase("knee_30deg_mid2mm_y2mm")]
        [TestCase("knee_20deg_mid4mm_y2mm")]
        [TestCase("A_finger_20deg_y2mm")]   // a finger growing out of a stem: every stem layer shares the stem's edge
        public void TheGridReproducesThePolygonCaster(string component)
        {
            string job = Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!,
                "TestData", "Components", component + ".cli");
            var layers = CliImporter.Import(job).Layers;

            var polygon = Deformations(Run(layers, StabilityAnalysisType.Polygon));
            var grid = Deformations(Run(layers, StabilityAnalysisType.DepthGrid));

            Assert.That(grid.Keys, Is.EquivalentTo(polygon.Keys), "the same analysis points");

            // Not identical: the polygon caster rounds its clipped regions to whole units, the grid takes every
            // deciding boundary from the layers' own contours. A handful of points differ by a few per cent. Below
            // a hundred-thousandth both are as good as zero, and a relative difference means nothing there. The
            // part's last layer is left out: on the 20 degree finger it is a 0.01mm sliver at the tip's end, where
            // the polygon caster finds no cantilever and the grid a vanishing one - whose root still lifts with the
            // mid region's edge, a few microns.
            const double negligible = 1e-5;
            var compared = polygon.Where(p => p.Key.layer < layers.Count - 1 && (p.Value != 0 || grid[p.Key] != 0)).ToList();
            int close = compared.Count(p => Math.Abs(grid[p.Key] - p.Value) <= Math.Max(negligible, 0.01 * Math.Max(Math.Abs(p.Value), Math.Abs(grid[p.Key]))));
            Assert.That(close, Is.GreaterThanOrEqualTo(0.99 * compared.Count), "points within 1%");
            Assert.That(compared.Sum(p => Math.Abs(grid[p.Key])), Is.EqualTo(compared.Sum(p => Math.Abs(p.Value))).Within(0.5).Percent,
                "summed deformation");
        }

        [Test]
        public void ARegionPrintedInMidAirIsUnsupportedUntilItIsBridged()
        {
            // A stem, and beside it a block that starts at z = 5 with nothing below it; a bridge at z = 9..10 joins
            // the two.
            var profile = new[] { (0.0, 0.0), (4.0, 0.0), (4.0, 9.0), (8.0, 9.0), (8.0, 5.0), (12.0, 5.0), (12.0, 10.0), (0.0, 10.0) };
            var results = Run(Extrude(profile), StabilityAnalysisType.DepthGrid);

            int floatingLayers = 0;
            foreach (var (z, points) in Analysed(results))
            {
                var block = points.Where(p => p.Center.X >= 8.0 - 1e-6).ToList();
                bool inMidAir = z > 5.0 + LayerMm && z < 9.0;
                if (inMidAir)
                {
                    floatingLayers++;
                    Assert.That(block, Is.Not.Empty, $"block at z={z:F2}");
                    Assert.That(block.All(p => p.Stability.Unsupported && p.Stability.ZDeformation == -1), $"block at z={z:F2}");
                }
                var others = inMidAir ? points.Except(block) : points;
                Assert.That(others.Any(p => p.Stability.Unsupported), Is.False, $"nothing else flagged at z={z:F2}");
            }
            Assert.That(floatingLayers, Is.GreaterThan(30), "analysed layers in mid-air - every third one of z 5..9");
        }

        [Test]
        public void APieceStandingOnlyOnABridgedIslandReachesThePlate()
        {
            // As above, but the top layers are two regions: the bridge, which joins stem and block, and a small
            // piece standing on the block alone. It reaches the plate through the block and the bridge - down, up
            // and down again.
            var profile = new[] { (0.0, 0.0), (4.0, 0.0), (4.0, 9.0), (8.0, 9.0), (8.0, 5.0), (12.0, 5.0), (12.0, 10.0),
                                  (11.0, 10.0), (11.0, 9.0), (10.0, 9.0), (10.0, 10.0), (0.0, 10.0) };
            var results = Run(Extrude(profile), StabilityAnalysisType.DepthGrid);

            int bridged = 0;
            foreach (var (z, points) in Analysed(results))
            {
                if (z < 9.0 + LayerMm)
                    continue;
                bridged++;
                Assert.That(points.Any(p => p.Center.X >= 11.0 - 1e-6), $"the piece on the block exists at z={z:F2}");
                Assert.That(points.Any(p => p.Stability.Unsupported), Is.False, $"nothing flagged at z={z:F2}");
            }
            Assert.That(bridged, Is.GreaterThan(5), "analysed layers above the bridge's underside");
        }

        private static Dictionary<(int layer, long x, long y), double> Deformations(List<LayerStabilityAnalysisResult> results)
        {
            var map = new Dictionary<(int, long, long), double>();
            for (int i = 0; i < results.Count; i++)
            {
                if (results[i] == null)
                    continue;
                foreach (var s in results[i].Stabilies)
                    map[(i, (long)Math.Round(s.Center.X * 1000), (long)Math.Round(s.Center.Y * 1000))] = s.Stability.ZDeformation;
            }
            return map;
        }

        private static IEnumerable<(double z, List<SegmentStability> points)> Analysed(List<LayerStabilityAnalysisResult> results)
        {
            for (int i = 0; i < results.Count; i++)
                if (results[i] != null && results[i].Stabilies.Count > 0)
                    yield return ((i + 1) * LayerMm, results[i].Stabilies);
        }

        /// <summary>
        /// A closed XZ profile extruded WidthMm along Y and sliced into LayerMm layers: every layer is the profile
        /// cut half way up it, as rectangles in XY.
        /// </summary>
        private static List<PolylineLayer> Extrude((double x, double z)[] profile)
        {
            double top = profile.Max(p => p.z);
            int count = (int)Math.Round(top / LayerMm);
            var layers = new List<PolylineLayer>(count);
            for (int k = 1; k <= count; k++)
            {
                double z = (k - 0.5) * LayerMm;
                var xs = new List<double>();
                for (int i = 0; i < profile.Length; i++)
                {
                    var (x1, z1) = profile[i];
                    var (x2, z2) = profile[(i + 1) % profile.Length];
                    if ((z1 <= z) != (z2 <= z))
                        xs.Add(x1 + (z - z1) * (x2 - x1) / (z2 - z1));
                }
                xs.Sort();
                var polylines = new List<Polyline2D>();
                for (int j = 0; j + 1 < xs.Count; j += 2)
                    polylines.Add(new Polyline2D
                    {
                        Id = 1,
                        Direction = 1,
                        Points = new[] { new Point2D(xs[j], 0), new Point2D(xs[j + 1], 0), new Point2D(xs[j + 1], WidthMm), new Point2D(xs[j], WidthMm), new Point2D(xs[j], 0) }
                    });
                layers.Add(new PolylineLayer { RawHeight = (int)Math.Round(k * LayerMm * 10000), Height = k * LayerMm, Polylines = polylines });
            }
            return layers;
        }
    }
}
