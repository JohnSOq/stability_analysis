using System.Reflection;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// A part analysed only over a few stretches of its height - ParallelStabilityAnalyser.AnalyseHeights, as the
    /// measurement point tests do - gives the points of those stretches exactly as the whole part's run does: every layer
    /// below still goes into the depth map and the anchor path field. The parts: a T over a leaning body (every ray of
    /// its edge completed by an anchor path), a 30 degree knee (aimed completions, anchor rotation), the half of the 8mm
    /// hollow cone (completions round a cut shell) and the bridge with interior points.
    /// </summary>
    [TestFixture]
    public class ReducedAnalysisTests
    {
        private static List<PolylineLayer> Layers(string component) =>
            CliImporter.Import(Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!,
                "TestData", "Components", component + ".cli")).Layers.ToList();

        [TestCase("tee_30deg_leaning_body_w20mm", 12.0, 14.0, false)]
        [TestCase("knee_30deg_mid12mm_y2mm", 4.0, 8.0, false)]
        [TestCase("hollow_cone_30deg_8mm_half", 5.0, 9.5, false)]
        [TestCase("bridge_20mm_y10mm", 5.0, 10.02, true)]
        public void APartAnalysedAroundAFewHeightsReadsAsTheWholeRun(string component, double lower, double upper, bool interior)
        {
            var layers = Layers(component);
            var settings = Analysed.ReferenceSettings();
            settings.InteriorPoints = interior;
            var heights = new List<(double From, double To)> { (lower - 0.15, lower + 0.15), (upper - 0.15, upper + 0.15) };

            var whole = Analysed.AnalysePoints(layers, null, settings);
            var reduced = Analysed.AnalysePoints(layers, heights, settings);

            bool Within(double z) => heights.Any(h => z >= h.From && z <= h.To);
            var expected = whole.Where(p => Within(p.z)).OrderBy(p => p.z).ThenBy(p => p.x).ThenBy(p => p.y).ToList();
            var got = reduced.OrderBy(p => p.z).ThenBy(p => p.x).ThenBy(p => p.y).ToList();
            Assert.That(got.Select(p => p.z).Distinct().Count(), Is.GreaterThanOrEqualTo(4), "both stretches analysed");
            Assert.That(got.Count, Is.EqualTo(expected.Count), "the same points");
            for (int i = 0; i < got.Count; i++)
                Assert.That(got[i], Is.EqualTo(expected[i]), $"point {i} at ({expected[i].x}, {expected[i].y}, z {expected[i].z})");
        }
    }
}
