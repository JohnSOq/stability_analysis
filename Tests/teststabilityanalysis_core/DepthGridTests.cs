using Clipper2ZLib;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// The depth grid: a ray finds the depth under it where the geometry puts it, and the points of a region that
    /// nothing joins to the build plate yet are unsupported, with -1 in place of a deflection.
    /// </summary>
    [TestFixture]
    public class DepthGridTests
    {
        private const double LayerMm = 0.03;
        private const double WidthMm = 2.0;

        private const double MmPerUnit = 0.001;

        private static StabilityAnalysisSettings Settings()
        {
            var process = new ProcessParameters { PowderMeltPoolDepth = 0.3, SolidMeltPoolDepths = 0.1, totalShrinkage = 0.013 };
            return new StabilityAnalysisSettings(midDeformationScale: 1, process, anchorDistanceCapMm: 1000.0, 0.1, 30, 100)
            {
                RayCount = 40,
                SanitizeLayerGeometry = false,
                AnchorPath = AnchorPathMode.Off
            };
        }

        private static List<LayerStabilityAnalysisResult> Run(IReadOnlyList<PolylineLayer> layers)
        {
            string exportFolder = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(exportFolder);
            try
            {
                return new ParallelStabilityAnalyser().ComputeStability(layers, Settings(), exportFolder);
            }
            finally
            {
                try { Directory.Delete(exportFolder, true); } catch { /* best effort */ }
            }
        }

        [Test]
        public void ARayEntersEveryLevelWhereTheUndersideReachesIt()
        {
            // Finger A at 20 degrees: a stem 4 x 3mm, the finger 2mm thick vertically and 15mm long. Its top layer at
            // z 6 lies on the finger alone, and the ray from the tip straight back has its underside under it: depth
            // d is reached d / tan 20 in from the edge, the analysis point lying 0.3mm in from it.
            double ta = Math.Tan(20 * Math.PI / 180);
            var profile = new[] { (0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (19.0, 3.0 + 15 * ta), (19.0, 5.0 + 15 * ta), (4.0, 5.0), (0.0, 5.0) };
            var layers = Extrude(profile);
            int top = (int)Math.Round(6.0 / LayerMm) - 1;
            double cut = (top + 0.5) * LayerMm, edge = 4 + (cut - 3) / ta;

            var ray = CastStraightBack(layers, top, edge - 0.3, WidthMm / 2);

            Assert.That(ray.ExitDistance, Is.EqualTo(2 / ta - 0.3).Within(0.005), "out through the finger's top face");
            var levels = Ladder(layers).LadderLevels(top);
            int checkedLevels = 0;
            for (int k = 0; k < levels.Count; k++)
            {
                double depth = levels[k].depth;
                if (depth <= 0 || depth / ta - 0.3 >= ray.ExitDistance - 0.01)
                    continue;
                Assert.That(ray.LevelEntry![k], Is.EqualTo(depth / ta - 0.3).Within(0.005), $"level {depth:F2}mm");
                checkedLevels++;
            }
            Assert.That(checkedLevels, Is.GreaterThan(10));
            Assert.That(ray.MaxDepth, Is.LessThan(2.0), "the finger's own depth, the stem out of reach");
        }

        [Test]
        public void TheDepthFallsBackBehindAToothUnderTheCantilever()
        {
            // A flat finger 2mm thick, x 4 to 20 at z 3 to 5, on a stem x 0 to 4, with a tooth x 14 to 15 hanging down
            // to z 1.5, short of the plate. The ray from the tip straight back is 2mm deep, 3.5 over the tooth, 2 again
            // behind it, and reaches the plate at the stem.
            var profile = new[] { (0.0, 0.0), (4.0, 0.0), (4.0, 3.0), (14.0, 3.0), (14.0, 1.5), (15.0, 1.5), (15.0, 3.0),
                                  (20.0, 3.0), (20.0, 5.0), (0.0, 5.0) };
            var layers = Extrude(profile);
            int top = layers.Count - 1;
            var ray = CastStraightBack(layers, top, 20 - 0.3, WidthMm / 2);
            var levels = Ladder(layers).LadderLevels(top);
            double DepthOf(int level) => level < levels.Count ? levels[level].depth : 0;
            // the deepest level material that deep holds: a level d deep needs every layer from d below the top one up
            double Held(double depth) => levels.Where(l => l.depth <= depth - LayerMm + 1e-9).Max(l => l.depth);

            Assert.That(ray.AnchorDistance, Is.EqualTo(15.7).Within(0.01), "the stem");
            Assert.That(ray.DepthSteps, Is.Not.Null, "the depth falls back behind the tooth");
            var steps = ray.DepthSteps!;
            var atTooth = steps.Single(s => Math.Abs(s.Distance - 4.7) < 0.01);
            Assert.That(DepthOf(atTooth.Level), Is.EqualTo(Held(3.5)).Within(1e-9), "as deep as the tooth over it");
            var behind = steps.Single(s => Math.Abs(s.Distance - 5.7) < 0.01);
            Assert.That(DepthOf(behind.Level), Is.EqualTo(Held(2.0)).Within(1e-9), "the finger's own depth behind it");
            Assert.That(steps.Where(s => s.Distance > 5.71 && s.Distance < 15.69), Is.Empty, "no change along the finger");

            // Every level the tooth reaches past the finger's depth holds on to the anchor only from the stem on.
            for (int k = 0; k < levels.Count; k++)
                if (levels[k].depth > Held(2.0) && levels[k].depth <= DepthOf(atTooth.Level))
                {
                    Assert.That(ray.LevelEntry![k], Is.EqualTo(4.7).Within(0.01), $"first entered at the tooth, level {levels[k].depth:F2}");
                    Assert.That(ray.LevelFinalEntry![k], Is.EqualTo(15.7).Within(0.01), $"last entered at the stem, level {levels[k].depth:F2}");
                }
        }

        [Test]
        public void ARegionPrintedInMidAirIsUnsupportedUntilItIsBridged()
        {
            // A stem, and beside it a block that starts at z = 5 with nothing below it; a bridge at z = 9..10 joins
            // the two.
            var profile = new[] { (0.0, 0.0), (4.0, 0.0), (4.0, 9.0), (8.0, 9.0), (8.0, 5.0), (12.0, 5.0), (12.0, 10.0), (0.0, 10.0) };
            var results = Run(Extrude(profile));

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
            var results = Run(Extrude(profile));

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

        private static List<Paths64> ClipperLayers(IReadOnlyList<PolylineLayer> layers) =>
            layers.Select(l => new Paths64(l.Polylines.Select(p => new Path64(p.Points.Select(q =>
                new Point64((long)Math.Round(q.X / MmPerUnit), (long)Math.Round(q.Y / MmPerUnit))))))).ToList();

        private static DepthLadderBuilder Ladder(IReadOnlyList<PolylineLayer> layers) =>
            new(ClipperLayers(layers), layers.Select(_ => LayerMm).ToList(), 30, ParallelStabilityAnalyser.LadderResolution.ToList());

        // The ray from (x, y) straight back along -x, cast on the depth map with top as the top layer, its ramp end and
        // where its depth falls back resolved as for a cantilever of the spider.
        private static Ray CastStraightBack(IReadOnlyList<PolylineLayer> layers, int top, double x, double y)
        {
            var paths = ClipperLayers(layers);
            var map = DepthMap.Create(paths, 0.05 / MmPerUnit);
            for (int j = 0; j <= top; j++)
                map.Add(j, paths[j], onPlate: j == 0);
            var ladder = Ladder(layers);
            var grids = new Dictionary<int, EdgeGrid>();
            var caster = new GridRayCaster(map, top, ladder.LadderLevels(top), ladder.SliceLevels(top), MmPerUnit,
                j => grids.TryGetValue(j, out var g) ? g : grids[j] = new EdgeGrid(paths[j]));
            var region = LayerRegion.CreateConnectionRegions(paths[top]).Single();
            var origin = new Point64((long)Math.Round(x / MmPerUnit), (long)Math.Round(y / MmPerUnit));
            var cast = caster.CastRays(new List<Point64> { origin }, region, 100, 40);
            caster.ResolveRampEndDepths(cast, ParallelStabilityAnalyser.RampFlatToleranceMm, ParallelStabilityAnalyser.KneeMinLevelsBelowOwnDepth);
            caster.FindDepthFalls(cast, new HashSet<Ray>(), ParallelStabilityAnalyser.RampFlatToleranceMm, ParallelStabilityAnalyser.KneeMinLevelsBelowOwnDepth);
            return cast[0].Rays.Single(r => Math.Abs(r.Orientation - Math.PI) < 1e-9);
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
