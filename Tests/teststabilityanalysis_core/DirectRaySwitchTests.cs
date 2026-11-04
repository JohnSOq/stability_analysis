using System.Reflection;
using NUnit.Framework;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// A direct ray switches to a support it crosses on the way to its anchor. The part: a wedge 30mm long and 16mm
    /// wide, flat on top level with its stem at z 14, its underside rising at 10 degrees to 2mm under the tip. Under it,
    /// 5mm from the tip, a thin column 1.2mm across hangs 3mm and splits into two legs leaning out at 40 degrees to the
    /// plate - nowhere does material under the wedge reach probe depth straight down. Only the rays straight back from
    /// the tip cross the column, and they are direct: they reach the plate through the stem.
    /// </summary>
    [TestFixture]
    public class DirectRaySwitchTests
    {
        [Test]
        public void ADirectRaySwitchesToASupportUnderTheCantilever()
        {
            // where the edge first reaches the tip, a layer below where the tip's end face goes straight up
            double alone = Tip("wedge_10deg_w16mm"), supported = Tip("wedge_10deg_w16mm_ysupport");

            // 0.48 alone and 0.26 held up; once 0.43 alone, 0.42 when the column only deepened the profile where it
            // stands and 0.11 when the direct ray alone switched to it
            Assert.That(alone, Is.GreaterThan(0.3), "a 30mm cantilever with nothing under it");
            Assert.That(supported, Is.LessThan(0.6 * alone), "held up by the support 5mm from the tip");
            Assert.That(supported, Is.GreaterThan(0), "still a cantilever out to the support");
        }

        private static double Tip(string component)
        {
            string job = Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!,
                "TestData", "Components", component + ".cli");
            string export = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(export);
            try
            {
                var results = new ParallelStabilityAnalyser().ComputeStability(CliImporter.Import(job).Layers, Analysed.ReferenceSettings(), export);
                // the analysed layer at z 12.09, its point at the middle of the tip
                const int layer = 402;
                var tip = results[layer].Stabilies.Where(s => s.InwardNormal.X < -0.9).MinBy(s => Math.Abs(s.Center.Y))!;
                Assert.That(tip.Center.X, Is.EqualTo(34).Within(0.01), "the tip");
                return tip.Stability.ZDeformation;
            }
            finally
            {
                try { Directory.Delete(export, true); } catch { /* best effort */ }
            }
        }
    }
}
