using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// RayCantileverAnalyser.ProfileFlexibility: the flexibility integrals of a cantilever over a piecewise linear
    /// depth profile, which the cantilever of a ray with a sampled depth profile is built from; and
    /// RayCantileverAnalyser.FreeCurlDeflection, how far the shrinking sheet curls such a cantilever.
    /// </summary>
    [TestFixture]
    public class TaperProfileTests
    {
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
        public void APrismaticBeamCurlsAsFarAsTheSheetsMomentBendsIt()
        {
            // The sheet's force eps ts at its eccentricity (h - ts) / 2 from the neutral axis, as a tip moment: M L^2 / 2I.
            double l = 7.0, h = 1.3, i = h * h * h / 12, m = Shrinkage * Sheet * (h - Sheet) / 2;
            Assert.That(RayCantileverAnalyser.FreeCurlDeflection(new[] { (0.0, h), (l, h) }, Sheet, Shrinkage),
                Is.EqualTo(m * l * l / (2 * i)).Within(1e-9).Percent);
        }

        [Test]
        public void TheCurlOfATaperMatchesDirectIntegration()
        {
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
                    double s = s0 + j * step, h = h0 + (h1 - h0) * j / n;
                    if (h > Sheet)
                        w += weight * 6 * Shrinkage * Sheet * (h - Sheet) / (h * h * h) * s;
                }
            }
            Assert.That(RayCantileverAnalyser.FreeCurlDeflection(nodes, Sheet, Shrinkage), Is.EqualTo(w).Within(1e-5).Percent);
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
