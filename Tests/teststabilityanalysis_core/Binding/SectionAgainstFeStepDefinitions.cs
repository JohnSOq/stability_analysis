using NUnit.Framework;
using TechTalk.SpecFlow;

namespace TestStabilityAnalysis
{
    /// <summary>
    /// The two references against each other, not the model: the 3D FE values of the extruded parts against 2D
    /// sections of the same profiles, both read from the feature's table. The sections were solved by
    /// SectionReferenceTool (ClaudeHelper\FEEvaluation, outside this repo) with the settings that make
    /// SectionReferenceSet's references.
    /// </summary>
    [Binding]
    public class SectionAgainstFeStepDefinitions
    {
        private sealed record FePoint(string Name, string Profile, double X, double Z, string Width, double Fe, double Section, double MaxOff);

        private static readonly List<FePoint> Points = new List<FePoint>();

        [Given(@"the FE points of the extruded parts")]
        public void GivenTheFePointsOfTheExtrudedParts(Table table)
        {
            lock (Points)
            {
                if (Points.Count > 0)
                    return;
                foreach (var row in table.Rows)
                    Points.Add(new FePoint(row["name"].Trim(), row["profile"].Trim(),
                        MeasurementPointStepDefinitions.Parse(row["x"]), MeasurementPointStepDefinitions.Parse(row["z"]),
                        row["width"].Trim(), MeasurementPointStepDefinitions.Parse(row["FE"]),
                        MeasurementPointStepDefinitions.Parse(row["section"]),
                        MeasurementPointStepDefinitions.ParseTolerance(row["max off"])));
            }
        }

        /// <summary>
        /// The single scale that best maps the sections onto the FE over the parts of one width, the residual as a
        /// share of the FE's RMS against the ceiling, and every point against its own "max off" at that scale.
        /// </summary>
        [Then(@"the 2D sections match the FE on the (.*) wide parts within (.*)")]
        public void ThenTheSectionsMatchTheFe(string width, string ceilingText)
        {
            double ceiling = MeasurementPointStepDefinitions.ParseTolerance(ceilingText);
            var group = Points.Where(p => p.Width == width).ToList();
            Assert.That(group, Is.Not.Empty, $"no FE point is on a {width} wide part");

            double scale = group.Sum(p => p.Section * p.Fe) / group.Sum(p => p.Section * p.Section);
            double rms = Math.Sqrt(group.Sum(p => Math.Pow(scale * p.Section - p.Fe, 2)) / group.Count);
            double error = rms / Math.Sqrt(group.Sum(p => p.Fe * p.Fe) / group.Count);
            TestContext.Progress.WriteLine($"FE AGAINST SECTIONS, {width} wide, {group.Count} points: FE = {scale:F4} x section, " +
                                           $"RMS {rms:E4} mm ({error:P1} of the FE's RMS, ceiling {ceiling:P0})");

            var broken = new List<string>();
            foreach (var p in group.OrderByDescending(p => Math.Abs(scale * p.Section / p.Fe - 1)))
            {
                double off = scale * p.Section / p.Fe - 1;
                bool over = Math.Abs(off) > p.MaxOff;
                TestContext.Progress.WriteLine($"   {p.Name,-18} section {p.Section:E4} scaled {scale * p.Section:E4} " +
                                               $"FE {p.Fe:E4} off {off,7:+0.0%;-0.0%}  max {p.MaxOff,4:0%}{(over ? "  BROKEN" : "")}");
                if (over)
                    broken.Add($"{p.Name} is off by {off:+0.0%;-0.0%} against a limit of {p.MaxOff:0%}");
            }

            Assert.Multiple(() =>
            {
                Assert.That(error, Is.LessThanOrEqualTo(ceiling),
                    $"the FE and the sections of the {width} wide parts have drifted {error:P1} apart - the table above shows where");
                Assert.That(broken, Is.Empty, "points where the FE and the section have moved apart:" + Environment.NewLine +
                                              string.Join(Environment.NewLine, broken));
            });
        }
    }
}
