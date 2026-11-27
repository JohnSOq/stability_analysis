using System.Globalization;
using System.Reflection;
using Clipper2ZLib;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// The model's lone cantilever against a plane-stress section of the same cantilever clamped at its root: only the
    /// beam the model makes of a depth profile - CantileverModel.FreeCurlDeflection, which a lone ray curls by -
    /// with nothing behind the root turning it and no ray sampling in between. The cases and their references are
    /// TestData/SingleCantilevers.tsv, written by SectionReferenceTool --cantilevers (ClaudeHelper\FEEvaluation,
    /// outside this repo; see its Cantilevers): linear tapers, prismatic beams, the arc wedges' cantilevers cut at
    /// their stem face (one side of a hole: thinner than the straight taper between their ends) and the same ends
    /// mirrored (the ball side: thicker).
    /// The section carries the 0.3mm melt pool under its underside as the model's section does. Each case is held to
    /// its own limit, 1.1 times its deviation plus 3 points as in the reference sets.
    /// </summary>
    [TestFixture]
    public class SingleCantileverTests
    {
        private const double Lip = 0.3, Sheet = 0.1, Shrinkage = 0.013, SampleMm = 0.05;

        private sealed record Case(string Name, string Family, double P1, double P2, double Length, double RootDepth,
            double Reference, double? MaxOff);

        [Test]
        public void ALoneCantileverCurlsAsItsClampedSectionDoes()
        {
            var lines = new List<string>();
            var failures = new List<string>();
            foreach (var family in Cases().GroupBy(c => c.Family))
            {
                var offs = new List<double>();
                foreach (var c in family)
                {
                    double model = CantileverModel.FreeCurlDeflection(Nodes(c), Sheet, Shrinkage);
                    double off = model / c.Reference - 1;
                    offs.Add(off);
                    lines.Add(string.Create(CultureInfo.InvariantCulture,
                        $"   {c.Name,-14} L/H {c.Length / c.RootDepth,6:F2}  model {model:E4}  section {c.Reference:E4}  off {off * 100,+6:+0.0;-0.0}%  max {(c.MaxOff is { } m ? $"{m * 100:F0}%" : "-")}"));
                    if (c.MaxOff is { } max && Math.Abs(off) > max)
                        failures.Add($"{c.Name}: off {off:P1}, max {max:P0}");
                }
                lines.Add(string.Create(CultureInfo.InvariantCulture,
                    $"{family.Key}: RMS off {Math.Sqrt(offs.Average(o => o * o)) * 100:F1}%, from {offs.Min() * 100:+0.0;-0.0}% to {offs.Max() * 100:+0.0;-0.0}%"));
            }
            TestContext.Out.WriteLine(string.Join(Environment.NewLine, lines));
            Assert.That(failures, Is.Empty);
        }

        [Test]
        public void ALoneRayCurlsAsItsProfileDoes()
        {
            // The analysis builds a lone ray's cantilever from its depth profile and solves the point with it alone:
            // that has to come out as the profile's free curl, or the test above would not be testing what the
            // analysis uses. The edge on the analysis point - no offset, no edge behind it - and no anchor region.
            var settings = Analysed.ReferenceSettings();
            foreach (var c in Cases().Where(c => c.Name is "lin20_L5" or "hole_R5_40" or "ball_R10_25"))
            {
                var depth = DepthOf(c);
                var ray = new Cantilever(0, c.Length, c.RootDepth, c.Length, true)
                {
                    DepthProfile = Samples(c.Length).Skip(1).SkipLast(1).Select(s => (s, depth(s))).ToArray()
                };
                var point = new Point64(0, 0);
                double alone = new CantileverModel().ComputeDeflection(
                    new FactorizedPointCantilevers(new List<FactorizedCantilever> { new FactorizedCantilever(ray, 1) }, point, c.RootDepth), settings, 0, point);
                Assert.That(alone, Is.EqualTo(CantileverModel.FreeCurlDeflection(Nodes(c), Sheet, Shrinkage)).Within(1e-4).Percent, c.Name);
            }
        }

        // The section depths the model curls: the melt pool under the depth, from the edge to the root.
        private static List<(double s, double h)> Nodes(Case c)
        {
            var depth = DepthOf(c);
            return Samples(c.Length).Select(s => (s, Lip + depth(s))).ToList();
        }

        private static IEnumerable<double> Samples(double length)
        {
            int n = Math.Max(1, (int)Math.Ceiling(length / SampleMm - 1e-9));
            return Enumerable.Range(0, n + 1).Select(k => length * k / n);
        }

        // As Cantilevers in the section tool makes them: s from the edge (0) to the root (length).
        private static Func<double, double> DepthOf(Case c)
        {
            double l = c.Length, h = c.RootDepth;
            // one side of a hole of radius r: the face's height under the point s back from the edge, the face
            // vertical at the root
            double Hole(double s) => h - Math.Sqrt(Math.Max(0, c.P1 * c.P1 - Math.Pow(c.P1 - l + s, 2)));
            return c.Family switch
            {
                "lin" => s => s * Math.Tan(c.P1 * Math.PI / 180),
                "pri" => _ => c.P1,
                "hole" => Hole,
                "ball" => s => h - Hole(l - s),
                _ => throw new InvalidDataException($"unknown family {c.Family}")
            };
        }

        private static List<Case> Cases()
        {
            string path = Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!, "TestData", "SingleCantilevers.tsv");
            double D(string v) => double.Parse(v, CultureInfo.InvariantCulture);
            return File.ReadAllLines(path).Skip(1).Where(l => l.Length > 0).Select(l => l.Split('\t')).Select(f => new Case(
                f[0], f[1], D(f[2]), D(f[3]), D(f[4]), D(f[5]), D(f[6]),
                f.Length > 7 && f[7].TrimEnd('%').Length > 0 ? D(f[7].TrimEnd('%')) / 100 : null)).ToList();
        }
    }
}
