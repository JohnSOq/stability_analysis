using NUnit.Framework;
using TechTalk.SpecFlow;

namespace TestStabilityAnalysis
{
    [Binding]
    public class MeasurementPointStepDefinitions
    {
        private static readonly Dictionary<string, MeasurementPoint> Requested = new Dictionary<string, MeasurementPoint>();
        private static readonly Dictionary<string, ResolvedPoint> Resolved = new Dictionary<string, ResolvedPoint>();

        [Given(@"the measurement points")]
        public void GivenTheMeasurementPoints(Table table)
        {
            lock (Requested)
            {
                if (Requested.Count > 0)
                    return;

                foreach (var row in table.Rows)
                {
                    var point = new MeasurementPoint
                    {
                        Name = row["name"].Trim(),
                        Component = row["component"].Trim(),
                        X = Parse(row["x"]),
                        Y = Parse(row["y"]),
                        Z = Parse(row["z"])
                    };

                    string reference = row.ContainsKey("reference") ? row["reference"].Trim() : string.Empty;
                    if (reference.Length > 0)
                        point.Reference = Parse(reference);

                    Requested[point.Name] = point;
                }
            }
        }

        private static double Parse(string text) =>
            double.Parse(text.Trim(), System.Globalization.CultureInfo.InvariantCulture);

        /// <summary>
        /// Resolving is deferred to first use and cached, so a component is only analysed when a scenario
        /// actually asks about one of its points.
        /// </summary>
        private static ResolvedPoint Get(string name)
        {
            lock (Resolved)
            {
                if (Resolved.TryGetValue(name, out var already))
                    return already;

                Assert.That(Requested.ContainsKey(name), Is.True,
                    $"'{name}' is not in the measurement point table");

                var resolved = Analysed.Resolve(Requested[name]);

                Assert.That(resolved.DistanceToRequested, Is.LessThanOrEqualTo(Analysed.MaxMatchDistanceMm),
                    $"'{name}' at ({Requested[name].X}, {Requested[name].Y}, {Requested[name].Z}): nearest analysed point is " +
                    $"{resolved.DistanceToRequested:F3}mm away at ({resolved.X:F3}, {resolved.Y:F3}, {resolved.Z:F3}). " +
                    "Either the coordinate is wrong, or that place is not analysed at all - a fully stable point " +
                    "is recorded with zero deformation and no ray data, and an unanalysed layer has none.");

                Assert.That(double.IsFinite(resolved.Deformation), Is.True,
                    $"'{name}' resolved to a point whose deformation is not finite - see NonFiniteSystemCount");

                Resolved[name] = resolved;
                return resolved;
            }
        }

        /// <summary>
        /// Compares a point against a multiple of another, within a tolerance given per relation.
        ///
        /// The factor is what lets a relation say something quantitative without pinning an absolute value:
        /// "the 3mm finger stays under five eighths of the 6mm one" survives any recalibration of the model,
        /// where a threshold in millimetres would not. A factor of 1 is a plain ordering.
        ///
        /// The tolerance is per relation rather than global because how tightly a pair can be separated
        /// depends on the pair: two points on one component may sit a percent apart and mean it, while a
        /// comparison across components carries far more slack. It is relative to the larger of the two
        /// quantities being compared, so the same figure means the same thing at any magnitude.
        /// </summary>
        private static void Compare(string left, string relation, string factorText, string right, string toleranceText)
        {
            double factor = Parse(factorText);
            double tolerance = ParseTolerance(toleranceText);

            var a = Get(left.Trim());
            var b = Get(right.Trim());
            double target = factor * b.Deformation;
            double slack = tolerance * Math.Max(Math.Abs(a.Deformation), Math.Abs(target));

            string described = Math.Abs(factor - 1.0) < 1e-12
                ? $"{right} = {b.Deformation:E6}"
                : $"{factor} x {right} = {factor} x {b.Deformation:E6} = {target:E6}";
            string detail = $"{left} = {a.Deformation:E6}, {described}, " +
                            $"off by {a.Deformation - target:E3} against a tolerance of {slack:E3} ({tolerance:P2})";

            switch (relation.Trim().ToLowerInvariant())
            {
                case "higher":
                    Assert.That(a.Deformation, Is.GreaterThan(target - slack), detail);
                    break;
                case "lower":
                    Assert.That(a.Deformation, Is.LessThan(target + slack), detail);
                    break;
                case "equal":
                    Assert.That(Math.Abs(a.Deformation - target), Is.LessThanOrEqualTo(slack), detail);
                    break;
                default:
                    Assert.Fail($"unknown relation '{relation}' - expected higher, lower or equal");
                    break;
            }
        }

        /// <summary>Accepts either a fraction (0.05) or a percentage (5%).</summary>
        private static double ParseTolerance(string text)
        {
            text = text.Trim();
            return text.EndsWith("%")
                ? Parse(text.Substring(0, text.Length - 1)) / 100.0
                : Parse(text);
        }

        [Then(@"(.*) has a (.*) deformation than (.*) times (.*) within (.*)")]
        public void ThenHasARelationToAMultipleOf(string left, string relation, string factor, string right, string tolerance) =>
            Compare(left, relation, factor, right, tolerance);

        [Then(@"(.*) has an equal deformation to (.*) times (.*) within (.*)")]
        public void ThenHasAnEqualDeformationToAMultipleOf(string left, string factor, string right, string tolerance) =>
            Compare(left, "equal", factor, right, tolerance);

        /// <summary>Prints every measurement point's resolved value - the quickest way to see where the
        /// model currently sits when adding points or writing new relations.</summary>
        [Then(@"the measurement point values are reported")]
        public void ThenTheMeasurementPointValuesAreReported()
        {
            foreach (var point in Requested.Values.OrderBy(p => p.Component).ThenBy(p => p.Name))
            {
                var r = Get(point.Name);
                TestContext.Progress.WriteLine($"POINT {point.Name,-28} {point.Component,-16} " +
                    $"asked ({point.X,9:F3},{point.Y,9:F3},{point.Z,7:F3}) matched ({r.X,9:F3},{r.Y,9:F3},{r.Z,7:F3}) " +
                    $"d={r.DistanceToRequested:F3}mm  deformation={r.Deformation:E6}");
            }
        }

        /// <summary>
        /// Reports how well the model tracks the FE reference once calibration is taken out, by fitting the
        /// single scale that best maps computed onto reference and reporting the residual. Deliberately not
        /// an assertion: the tool is used by comparing geometries against each other, so absolute agreement
        /// is a quality signal to watch while working, not a contract. The ordering assertions are the
        /// contract.
        /// </summary>
        [Then(@"the accuracy against the FE reference is reported")]
        public void ThenTheAccuracyAgainstTheFeReferenceIsReported()
        {
            var withReference = Requested.Values.Where(p => p.Reference.HasValue).ToList();
            if (withReference.Count == 0)
            {
                TestContext.Progress.WriteLine("ACCURACY: no measurement point carries a reference value - nothing to compare.");
                return;
            }

            var pairs = withReference
                .Select(p => (computed: Get(p.Name).Deformation, reference: p.Reference!.Value, p.Name))
                .ToList();

            // Least squares through the origin: the scale that minimises sum (s*computed - reference)^2.
            double numerator = pairs.Sum(t => t.computed * t.reference);
            double denominator = pairs.Sum(t => t.computed * t.computed);
            Assert.That(denominator, Is.GreaterThan(0), "every computed deformation is zero - nothing to scale");
            double scale = numerator / denominator;

            double rms = Math.Sqrt(pairs.Sum(t => Math.Pow(scale * t.computed - t.reference, 2)) / pairs.Count);
            double referenceRms = Math.Sqrt(pairs.Sum(t => t.reference * t.reference) / pairs.Count);

            TestContext.Progress.WriteLine($"ACCURACY over {pairs.Count} points: optimal scale = {scale:F4}, " +
                                           $"RMS = {rms:E4} mm ({rms / referenceRms:P1} of reference RMS)");
            foreach (var t in pairs.OrderByDescending(t => Math.Abs(scale * t.computed - t.reference)))
                TestContext.Progress.WriteLine($"   {t.Name,-28} computed {t.computed:E4} scaled {scale * t.computed:E4} " +
                                               $"reference {t.reference:E4} residual {scale * t.computed - t.reference:+0.00000E+00;-0.00000E+00}");
        }
    }
}
