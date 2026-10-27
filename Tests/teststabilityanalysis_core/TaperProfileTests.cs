using Clipper2ZLib;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// RayCantileverAnalyser.ProfileFlexibility: the flexibility integrals of a cantilever over a piecewise linear
    /// depth profile, which the cantilever of a ray with a sampled depth profile is built from;
    /// RayCantileverAnalyser.FreeCurlDeflection, how far the shrinking sheet curls such a cantilever over its effective
    /// depth (RayCantileverAnalyser.EffectiveCurlDepth); and the cap
    /// node, where a walked cantilever stops curling.
    /// </summary>
    [TestFixture]
    public class TaperProfileTests
    {
        [Test]
        public void WalkingAFingerPastItsCapLeavesALoneCantileverAsItWas()
        {
            // A 2mm finger at 20 degrees: the ray crosses it and reaches 5.85mm where it leaves the top layer. Walked,
            // the same ray runs on down the wall past its cap, under powder, to a stem 30mm deep. Alone, nothing
            // loads the part past the cap, so only the curl of the part before it moves the tip, whatever lies beyond.
            var settings = new StabilityAnalysisSettings(1, new ProcessParameters { PowderMeltPoolDepth = 0.3, SolidMeltPoolDepths = 0.1, totalShrinkage = 0.013 }, 1000, 0.1, 30);
            var analysisPoint = new Point64(300, 0);
            var contourPoint = new Point64(0, 0);
            double exit = 2.13, depth = 5.85;
            var profile = new[] { (0.5, 1.4), (1.0, 2.7), (1.5, 4.1) };

            Ray Finger() => new Ray(0, exit, depth, exit, true) { DepthProfile = profile };
            double Deflection(Ray ray) => new RayCantileverAnalyser().ComputeDeflection(
                new FactorizedPointRays(new List<FactorizedRay> { new FactorizedRay(ray, 1) }, analysisPoint, depth), settings, 0.3, contourPoint);

            var walked = Finger();
            walked.WalkLength = 11.0;
            walked.WalkDepth = 30.0;
            walked.WalkProfile = new[] { (8.0, 21.9), (11.0, 22.4), (11.0, 30.0) };
            walked.CapDistance = exit;

            double asCast = Deflection(Finger());
            Assert.That(asCast, Is.GreaterThan(0));
            Assert.That(Deflection(walked), Is.EqualTo(asCast).Within(1e-9).Percent);

            // Without the cap node the shrinkage would curl the wall all the way down to the stem.
            walked.CapDistance = double.PositiveInfinity;
            Assert.That(Deflection(walked), Is.GreaterThan(asCast));
        }

        [Test]
        public void TheWalkStopsAtTheFirstBendAndCurlsToTheContourBoundButNotShortOfTheExit()
        {
            // A wall leaning out from 2mm, dropping straight down at 4mm, then turning back towards the free edge.
            var trace = new WalkTrace(2, 1);
            Assert.That(trace.Step(3, 1.5), Is.True);
            Assert.That(trace.Step(4, 2), Is.True);
            Assert.That(trace.Step(4, 3), Is.True, "a straight drop is no bend");
            Assert.That(trace.Step(3.995, 3.5), Is.True, "a step back within the tolerance is no bend");
            Assert.That(trace.Bent, Is.False);
            Assert.That(trace.Step(3.5, 4), Is.False, "the wall turns back: the walk ends");
            Assert.That(trace.Bent, Is.True);
            Assert.That((trace.Entry, trace.Depth), Is.EqualTo((4.0, 3.5)), "where it was before the bend");

            // ray exit 2, anchored at 2: the walk carried the pivot to 4
            var ray = new Ray(0, 2, 1, 2, true);
            trace.Finish(ray, 10, new[] { 5.0, 4, 3, 2, 1, 0 }, 0.1);
            Assert.That(ray.WalkLength, Is.EqualTo(4));
            Assert.That(ray.ReachedDepth, Is.EqualTo(3), "no deeper than before the bend");
            Assert.That(ray.CapDistance, Is.EqualTo(4), "the walk ends before the contour bound");

            var bounded = new Ray(0, 2, 1, 2, true);
            trace.Finish(bounded, 3, new[] { 5.0, 4, 3, 2, 1, 0 }, 0.1);
            Assert.That(bounded.CapDistance, Is.EqualTo(3), "the contour bound comes before the walk's end");

            var exitBeyond = new Ray(0, 3.5, 1, 2, true);
            trace.Finish(exitBeyond, 3, new[] { 5.0, 4, 3, 2, 1, 0 }, 0.1);
            Assert.That(exitBeyond.CapDistance, Is.EqualTo(3.5), "never short of the exit");
        }

        [Test]
        public void APrismaticBeamGivesTheTextbookFlexibilityAndStiffness()
        {
            double l = 7.0, h = 1.3, i = h * h * h / 12;
            var f = RayCantileverAnalyser.ProfileFlexibility(new[] { (0.0, h), (l, h) });

            Assert.That(f.F1, Is.EqualTo(l / i).Within(1e-12).Percent);
            Assert.That(f.Fs, Is.EqualTo(l * l / (2 * i)).Within(1e-12).Percent);
            Assert.That(f.Fss, Is.EqualTo(l * l * l / (3 * i)).Within(1e-12).Percent);
            Assert.That(f.Area, Is.EqualTo(h * l).Within(1e-12).Percent);

            double det = f.Fss * f.F1 - f.Fs * f.Fs;
            Assert.That(f.F1 / det, Is.EqualTo(12 * i / (l * l * l)).Within(1e-9).Percent, "12EI/L^3");
            Assert.That(f.Fs / det, Is.EqualTo(6 * i / (l * l)).Within(1e-9).Percent, "6EI/L^2");
            Assert.That(f.Fss / det, Is.EqualTo(4 * i / l).Within(1e-9).Percent, "4EI/L");
        }

        [Test]
        public void AStraightTaperMatchesDirectIntegration()
        {
            var nodes = new[] { (0.0, 0.3), (11.3, 9.05) };
            AssertMatchesDirectIntegration(nodes);
        }

        [Test]
        public void APiecewiseProfileMatchesDirectIntegration()
        {
            // The dome's radial profile, plus a nearly prismatic stretch that takes the Gauss branch.
            var nodes = new[] { (0.0, 0.3), (3.8, 1.8), (7.6, 4.8), (9.0, 4.9), (11.3, 9.05) };
            AssertMatchesDirectIntegration(nodes);
        }

        [Test]
        public void AConvexProfileIsSofterThanTheStraightTaperThroughTheSameEnds()
        {
            // Thinner along the way at the same tip and end: more flexible at the tip, and less mean depth.
            var straight = RayCantileverAnalyser.ProfileFlexibility(new[] { (0.0, 0.3), (11.3, 9.05) });
            var convex = RayCantileverAnalyser.ProfileFlexibility(new[] { (0.0, 0.3), (3.8, 1.8), (7.6, 4.8), (11.3, 9.05) });
            Assert.That(convex.Fss, Is.GreaterThan(straight.Fss));
            Assert.That(convex.Fs, Is.GreaterThan(straight.Fs));
            Assert.That(convex.F1, Is.GreaterThan(straight.F1));
            Assert.That(convex.Area, Is.LessThan(straight.Area));
        }

        private const double Sheet = 0.1, Shrinkage = 0.013;

        [Test]
        public void ASectionCurlsWithItsWholeDepthAwayFromTheEdgeAndWithTheReachNearIt()
        {
            Assert.That(RayCantileverAnalyser.EffectiveCurlDepth(20, 1.3), Is.EqualTo(1.3).Within(0.1).Percent);
            Assert.That(RayCantileverAnalyser.EffectiveCurlDepth(0, 30), Is.EqualTo(0.2068).Within(0.1).Percent);
        }

        [Test]
        public void TheCurlOfATaperMatchesDirectIntegration()
        {
            AssertCurlMatchesDirectIntegration(new[] { (0.0, 1.3), (7.0, 1.3) });
            AssertCurlMatchesDirectIntegration(new[] { (0.0, 0.3), (5.5, 2.3) });
            // the dome's radial profile with a nearly prismatic stretch (the Gauss branch) and one getting thinner
            AssertCurlMatchesDirectIntegration(new[] { (0.0, 0.3), (3.8, 1.8), (7.6, 4.8), (9.0, 4.9), (10.0, 4.2), (11.3, 9.05) });
        }

        [Test]
        public void OnlyTheSectionsDeeperThanTheSheetCurl()
        {
            Assert.That(RayCantileverAnalyser.FreeCurlDeflection(new[] { (0.0, 0.02), (3.0, Sheet) }, Sheet, Shrinkage), Is.EqualTo(0.0));
            // a sharp tip, as thin as nothing, crossing the sheet's depth part way along
            AssertCurlMatchesDirectIntegration(new[] { (0.0, 0.0), (5.5, 2.0) });
            AssertCurlMatchesDirectIntegration(new[] { (0.0, 0.6), (2.0, 0.05), (4.0, 1.5) });
        }

        private static void AssertCurlMatchesDirectIntegration((double s, double h)[] nodes)
        {
            double w = 0;
            for (int k = 1; k < nodes.Length; k++)
            {
                var (s0, h0) = nodes[k - 1];
                var (s1, h1) = nodes[k];
                const int n = 200000;
                double step = (s1 - s0) / n;
                for (int j = 0; j <= n; j++)
                {
                    double weight = (j == 0 || j == n ? 1 : j % 2 == 1 ? 4 : 2) * step / 3;
                    double s = s0 + j * step, h = RayCantileverAnalyser.EffectiveCurlDepth(s, h0 + (h1 - h0) * j / n);
                    if (h > Sheet)
                        w += weight * 6 * Shrinkage * Sheet * (h - Sheet) / (h * h * h) * s;
                }
            }
            // Gauss points step over the kink where the effective depth crosses the sheet's: 0.007% on the sharp tip
            Assert.That(RayCantileverAnalyser.FreeCurlDeflection(nodes, Sheet, Shrinkage), Is.EqualTo(w).Within(0.02).Percent);
        }

        private static void AssertMatchesDirectIntegration((double s, double h)[] nodes)
        {
            var f = RayCantileverAnalyser.ProfileFlexibility(nodes);

            // Composite Simpson on every segment, finely enough to be exact to far below the tolerance.
            double f1 = 0, fs = 0, fss = 0, area = 0;
            for (int k = 1; k < nodes.Length; k++)
            {
                var (s0, h0) = nodes[k - 1];
                var (s1, h1) = nodes[k];
                const int n = 20000;
                double step = (s1 - s0) / n;
                for (int j = 0; j <= n; j++)
                {
                    double w = (j == 0 || j == n ? 1 : j % 2 == 1 ? 4 : 2) * step / 3;
                    double s = s0 + j * step, h = h0 + (h1 - h0) * j / n;
                    double inv = 12 / (h * h * h);
                    f1 += w * inv;
                    fs += w * s * inv;
                    fss += w * s * s * inv;
                    area += w * h;
                }
            }

            Assert.That(f.F1, Is.EqualTo(f1).Within(1e-6).Percent, "int 1/I");
            Assert.That(f.Fs, Is.EqualTo(fs).Within(1e-6).Percent, "int s/I");
            Assert.That(f.Fss, Is.EqualTo(fss).Within(1e-6).Percent, "int s^2/I");
            Assert.That(f.Area, Is.EqualTo(area).Within(1e-9).Percent, "int h");
        }
    }
}
