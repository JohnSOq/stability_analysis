using Clipper2ZLib;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// CurvedPathAnchorDistanceField on parts built layer by layer here: 0.1mm layers, 0.25mm cells, 30mm probe depth.
    /// Every test compares the field with the brute-force shortest path search on many cells at several heights, and
    /// checks the distances against what the geometry says they must be.
    /// </summary>
    [TestFixture]
    public class AnchorPathFieldTests
    {
        private const double Layer = 0.1, CellMm = 0.25, Probe = 30, MmPerUnit = 0.001;

        [Test]
        public void AStackOfHsCountsEveryCrossbarOnTheWayDown()
        {
            // Three Hs, 5mm deep: legs 2mm wide and 10mm tall, crossbars 2mm thick, each H's legs on the crossbar
            // below.
            var field = Build(z =>
            {
                var shapes = new List<Path64>();
                if (z <= 10) { shapes.Add(Rect(0, 0, 2, 5)); shapes.Add(Rect(28, 0, 30, 5)); }
                else if (z <= 12) shapes.Add(Rect(0, 0, 30, 5));
                else if (z <= 22) { shapes.Add(Rect(6, 0, 8, 5)); shapes.Add(Rect(22, 0, 24, 5)); }
                else if (z <= 24) shapes.Add(Rect(6, 0, 24, 5));
                else if (z <= 34) { shapes.Add(Rect(12, 0, 14, 5)); shapes.Add(Rect(16, 0, 18, 5)); }
                return shapes;
            }, 34, -1, -1, 31, 6, new[] { 11.0, 12, 24, 30, 34 },
            (z, f) =>
            {
                // Sideways moves inside a leg cost the same as anywhere, so a path down the left side covers the
                // whole way across, from where it starts to the inside edge of the bottom-left leg at 2mm.
                if (Math.Abs(z - 12) < 1e-6)
                    // the lower crossbar's middle: half its span to either bottom leg
                    Assert.That(f.CurvedPathAnchorDistanceAt(15, 2.5), Is.EqualTo(15 - 2).Within(CellMm));
                if (Math.Abs(z - 30) < 1e-6)
                    Assert.That(f.CurvedPathAnchorDistanceAt(12.5, 2.5), Is.EqualTo(12.5 - 2).Within(CellMm));
                if (Math.Abs(z - 34) < 1e-6)
                    // the top, with the bottom of the window 30mm down in the bottom legs
                    Assert.That(f.CurvedPathAnchorDistanceAt(13, 2.5), Is.EqualTo(13 - 2).Within(CellMm));
            });
        }

        [Test]
        public void ATableOnATableIsReachedAcrossBothTops()
        {
            // Legs of radius 5 at (+-20, 0), a round top of 50mm, legs at (0, +-20), another round top; legs 10mm
            // tall, tops 2mm: 24mm, shorter than the probe depth, so the paths run down to the plate.
            var field = Build(z =>
            {
                var shapes = new List<Path64>();
                if (z <= 10) { shapes.Add(Circle(-20, 0, 5)); shapes.Add(Circle(20, 0, 5)); }
                else if (z <= 12) shapes.Add(Circle(0, 0, 25));
                else if (z <= 22) { shapes.Add(Circle(0, -20, 5)); shapes.Add(Circle(0, 20, 5)); }
                else if (z <= 24) shapes.Add(Circle(0, 0, 25));
                return shapes;
            }, 24, -26, -26, 26, 26, new[] { 12.0, 18, 24 },
            (z, f) =>
            {
                if (Math.Abs(z - 24) < 1e-6)
                {
                    // the centre of the top: 15mm to an upper leg, and from under it about 20mm to a lower one
                    Assert.That(f.CurvedPathAnchorDistanceAt(0, 0), Is.InRange(33.0, 37.0));
                    // on an upper leg's centre: straight down it, then across the lower top to the edge of a lower leg
                    Assert.That(f.CurvedPathAnchorDistanceAt(0, 20), Is.EqualTo(Math.Sqrt(800) - 5).Within(2 * CellMm));
                }
            });
        }

        [TestCase(0.0)]
        [TestCase(0.5)]
        public void AThinHelixCostsTheProbeDepthOverTheTangentOfItsAngle(double bottomStep)
        {
            // Helices of radius 15 at 20, 30, 45 and 60 degrees from horizontal: a 2mm wide band, 3mm long along the
            // helix in every layer. Going down the probe depth along one takes P / tan(angle) sideways, less up to
            // the band's own length, and a little less again for keeping to the inside of the curve.
            double[] angles = { 20, 30, 45, 60 };
            double radius = 15, band = 3, height = 45;
            (double x, double y)[] centres = { (0, 0), (40, 0), (0, 40), (40, 40) };
            var field = Build(z =>
            {
                var shapes = new List<Path64>();
                for (int h = 0; h < angles.Length; h++)
                {
                    double at = z / (radius * Math.Tan(angles[h] * Math.PI / 180));
                    shapes.Add(Sector(centres[h].x, centres[h].y, radius - 1, radius + 1, at - band / radius / 2, at + band / radius / 2));
                }
                return shapes;
            }, height, -17, -17, 57, 57, new[] { 31.0, 38, 45 },
            (z, f) =>
            {
                for (int h = 0; h < angles.Length; h++)
                {
                    // with the bottom moving in steps the probe depth is up to one step deeper
                    double along = Probe / Math.Tan(angles[h] * Math.PI / 180);
                    double alongDeepest = (Probe + bottomStep) / Math.Tan(angles[h] * Math.PI / 180);
                    double at = z / (radius * Math.Tan(angles[h] * Math.PI / 180));
                    var (x, y) = (centres[h].x + radius * Math.Cos(at), centres[h].y + radius * Math.Sin(at));
                    Assert.That(f.CurvedPathAnchorDistanceAt(x, y), Is.InRange((along - band) * (radius - 1) / radius - 1, alongDeepest * (radius + 1) / radius + 1),
                        $"{angles[h]} degrees at z {z}");
                }
            }, bottomStep);
        }

        [Test]
        public void AStackOfTubesIsWalkedAroundEveryWall()
        {
            // Tubes lying along y, 10mm long, 5mm outer and 4mm inner radius, each resting on the one below, fused
            // over 0.2mm. Down one tube a path runs round its wall: out to the side and back, about twice the radius.
            double[] centres = { 5, 14.8, 24.6, 34.4 };
            var field = Build(z =>
            {
                var shapes = new List<Path64>();
                foreach (double zc in centres)
                {
                    double dz = Math.Abs(z - zc);
                    if (dz >= 5)
                        continue;
                    double outer = Math.Sqrt(25 - dz * dz);
                    if (dz >= 4)
                        shapes.Add(Rect(-outer, 0, outer, 10));
                    else
                    {
                        double inner = Math.Sqrt(16 - dz * dz);
                        shapes.Add(Rect(-outer, 0, -inner, 10));
                        shapes.Add(Rect(inner, 0, outer, 10));
                    }
                }
                return shapes;
            }, 39.4, -6, -1, 6, 11, new[] { 20.0, 30, 39.4 },
            (z, f) =>
            {
                if (Math.Abs(z - 39.4) < 1e-6)
                    // from the top of the top tube, down round three tubes and part of the fourth
                    Assert.That(f.CurvedPathAnchorDistanceAt(0, 5), Is.GreaterThan(2 * 2 * 4));
            });
        }

        [Test]
        public void AFloatingBlockIsAnchoredOnceItIsTallerThanTheProbeDepth()
        {
            // A post on the plate so the build has a first layer, and beside it a block printed from 5mm up in mid-air.
            var field = Build(z =>
            {
                var shapes = new List<Path64> { Rect(0, 0, 2, 2) };
                if (z > 5)
                    shapes.Add(Rect(10, 0, 14, 4));
                return shapes;
            }, 40, -1, -1, 15, 5, new[] { 20.0, 34.9, 35.2, 40 },
            (z, f) =>
            {
                float d = f.CurvedPathAnchorDistanceAt(12, 2);
                if (z < 35)
                    Assert.That(d, Is.EqualTo(float.PositiveInfinity), $"floating at z {z}");
                else
                    Assert.That(d, Is.EqualTo(0f), $"30mm of block below it at z {z}");
            });
        }

        // Builds the part layer by layer up to the given height; at each check height compares the field with the
        // brute-force search on 40 cells spread over the newest layer, and runs the test's own checks.
        private static CurvedPathAnchorDistanceField Build(Func<double, List<Path64>> layerAt, double height, double minX, double minY,
            double maxX, double maxY, double[] checkAt, Action<double, CurvedPathAnchorDistanceField> check, double bottomStep = 0)
        {
            var field = new CurvedPathAnchorDistanceField(minX, minY, maxX, maxY, CellMm, MmPerUnit, Probe, bottomStep);
            int layers = (int)Math.Round(height / Layer);
            for (int k = 1; k <= layers; k++)
            {
                double z = Math.Round(k * Layer, 6);
                var paths = new Paths64(layerAt(z - Layer / 2));
                field.Add(paths, z);
                if (!checkAt.Any(c => Math.Abs(c - z) < 1e-6))
                    continue;
                int compared = 0;
                var cells = field.NewestLayer().ToList();
                foreach (var (x, y, d) in cells.Where((_, i) => i % Math.Max(1, cells.Count / 40) == 0))
                {
                    float brute = AnchorPathFieldOracle.BruteForceAt(field, x, y);
                    if (float.IsPositiveInfinity(brute))
                        Assert.That(d, Is.EqualTo(float.PositiveInfinity), $"({x:F2}, {y:F2}) at z {z}");
                    else
                        Assert.That(d, Is.EqualTo(brute).Within(1e-3), $"({x:F2}, {y:F2}) at z {z}");
                    compared++;
                }
                Assert.That(compared, Is.GreaterThan(0), $"cells to compare at z {z}");
                check(z, field);
            }
            return field;
        }

        private static Point64 P(double x, double y) => new Point64(Math.Round(x / MmPerUnit), Math.Round(y / MmPerUnit));

        private static Path64 Rect(double x0, double y0, double x1, double y1) =>
            new Path64 { P(x0, y0), P(x1, y0), P(x1, y1), P(x0, y1) };

        private static Path64 Circle(double cx, double cy, double r)
        {
            var path = new Path64();
            for (int k = 0; k < 128; k++)
                path.Add(P(cx + r * Math.Cos(2 * Math.PI * k / 128), cy + r * Math.Sin(2 * Math.PI * k / 128)));
            return path;
        }

        // The piece of the ring between the radii from angle a0 to a1, anticlockwise.
        private static Path64 Sector(double cx, double cy, double r0, double r1, double a0, double a1)
        {
            var path = new Path64();
            const int steps = 16;
            for (int k = 0; k <= steps; k++)
            {
                double a = a0 + (a1 - a0) * k / steps;
                path.Add(P(cx + r1 * Math.Cos(a), cy + r1 * Math.Sin(a)));
            }
            for (int k = steps; k >= 0; k--)
            {
                double a = a0 + (a1 - a0) * k / steps;
                path.Add(P(cx + r0 * Math.Cos(a), cy + r0 * Math.Sin(a)));
            }
            return path;
        }
    }
}
