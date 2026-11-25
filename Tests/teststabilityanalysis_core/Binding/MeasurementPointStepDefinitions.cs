using NUnit.Framework;
using TechTalk.SpecFlow;

namespace TestStabilityAnalysis
{
    [Binding]
    public class MeasurementPointStepDefinitions
    {
        private static readonly Dictionary<string, MeasurementPoint> Requested = new Dictionary<string, MeasurementPoint>();
        private static readonly Dictionary<string, ResolvedPoint> Resolved = new Dictionary<string, ResolvedPoint>();

        // The points each feature's own table names: an accuracy step looks at its feature's points only, while
        // relations may name any point of any table.
        private static readonly Dictionary<string, List<string>> PointsOfFeature = new Dictionary<string, List<string>>();

        private readonly FeatureContext _feature;

        public MeasurementPointStepDefinitions(FeatureContext feature)
        {
            _feature = feature;
        }

        [Given(@"the measurement points")]
        public void GivenTheMeasurementPoints(Table table)
        {
            lock (Requested)
            {
                string title = _feature.FeatureInfo.Title;
                if (PointsOfFeature.ContainsKey(title))
                    return;

                var names = new List<string>();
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
                    if (row.ContainsKey("fit"))
                        point.InFit = row["fit"].Trim().ToLowerInvariant() != "no";
                    string maxOff = row.ContainsKey("max off") ? row["max off"].Trim() : string.Empty;
                    if (maxOff.Length > 0)
                        point.MaxOff = ParseTolerance(maxOff);

                    if (Requested.TryGetValue(point.Name, out var other))
                        Assert.That(other.Component == point.Component && other.X == point.X && other.Y == point.Y && other.Z == point.Z,
                            Is.True, $"'{point.Name}' is named by two tables, at two different places");
                    Requested[point.Name] = point;
                    Analysed.Expect(point);
                    names.Add(point.Name);
                }
                PointsOfFeature[title] = names;
            }
        }

        // A feature's direction averages: one point of the model and the FE averaged over a ring's directions.
        private static readonly Dictionary<string, List<(string Name, string[] Members, bool InFit, double? MaxOff)>> AveragesOfFeature
            = new Dictionary<string, List<(string, string[], bool, double?)>>();

        /// <summary>
        /// Points averaged over the directions of a ring - "of" lists the directions, each a point named
        /// name@direction - and held to the reference as one point: the model and the FE each averaged. On an
        /// axisymmetric part the directions are one case; the FE mesh, aligned with x and y, reads them apart, by up
        /// to half on the coarse mesh. The directions themselves are listed with fit = no and no limit of their own.
        /// </summary>
        [Given(@"the direction averages")]
        public void GivenTheDirectionAverages(Table table)
        {
            lock (Requested)
            {
                string title = _feature.FeatureInfo.Title;
                if (AveragesOfFeature.ContainsKey(title))
                    return;
                AveragesOfFeature[title] = table.Rows.Select(row =>
                {
                    string name = row["name"].Trim();
                    var members = row["of"].Split(' ', StringSplitOptions.RemoveEmptyEntries).Select(d => $"{name}@{d}").ToArray();
                    foreach (var m in members)
                        Assert.That(Requested.TryGetValue(m, out var p) && p.Reference.HasValue && !p.InFit && !p.MaxOff.HasValue, Is.True,
                            $"'{m}' of the direction average '{name}' is not a point with a reference, fit = no and no limit of its own");
                    string maxOff = row["max off"].Trim();
                    return (name, members, row["fit"].Trim().ToLowerInvariant() != "no",
                        maxOff.Length > 0 ? ParseTolerance(maxOff) : (double?)null);
                }).ToList();
            }
        }

        internal static double Parse(string text) =>
            double.Parse(text.Trim(), System.Globalization.CultureInfo.InvariantCulture);

        private List<MeasurementPoint> PointsOfThisFeature()
        {
            lock (Requested)
                return PointsOfFeature[_feature.FeatureInfo.Title].Select(n => Requested[n]).ToList();
        }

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
                    $"'{name}' is not in any measurement point table");

                var resolved = Analysed.Resolve(Requested[name]);

                Assert.That(resolved.DistanceToRequested, Is.LessThanOrEqualTo(Analysed.MaxMatchDistanceMm),
                    $"'{name}' at ({Requested[name].X}, {Requested[name].Y}, {Requested[name].Z}): " +
                    $"nearest analysed point is {resolved.DistanceToRequested:F3}mm away at ({resolved.X:F3}, {resolved.Y:F3}, {resolved.Z:F3}). " +
                    "Either the coordinate is wrong, or that place is not analysed at all - a fully stable point " +
                    "is recorded with zero deformation and no ray data, and an unanalysed layer has none.");

                Assert.That(double.IsFinite(resolved.Deformation), Is.True,
                    $"'{name}' resolved to a point whose deformation is not finite - see the non-finite stiffness warnings");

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
            TestContext.Progress.WriteLine(detail);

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
        internal static double ParseTolerance(string text)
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

        /// <summary>Prints every measurement point's resolved value - the quickest way to see where the model
        /// currently sits when adding points or writing new relations.</summary>
        [Then(@"the measurement point values are reported")]
        public void ThenTheMeasurementPointValuesAreReported()
        {
            foreach (var point in PointsOfThisFeature().OrderBy(p => p.Component).ThenBy(p => p.Name))
            {
                var r = Get(point.Name);
                TestContext.Progress.WriteLine($"POINT {point.Name,-28} {point.Component,-24} " +
                    $"asked ({point.X,9:F3},{point.Y,9:F3},{point.Z,7:F3}) matched ({r.X,9:F3},{r.Y,9:F3},{r.Z,7:F3}) " +
                    $"d={r.DistanceToRequested:F3}mm  deformation={r.Deformation:E6}");
            }
        }

        /// <summary>
        /// How well the model tracks the reference - the FE reference set, or the 2D sections of the extruded
        /// parts - once calibration is taken out: the single scale that best maps computed onto reference, and the
        /// residual as a share of the reference RMS, over this feature's points that take part in the fit. Then
        /// every point with a "max off" of its own, fitted or not, is held to it at that scale.
        ///
        /// The ceiling and the per-point limits are a guard against breaking the model, not a target to tune
        /// against. The tool is used by comparing geometries with each other, and the ratio relations are the
        /// contract for that; absolute agreement is what to watch while working on the model. So each limit sits
        /// a little above where the model is now: a point with a large limit is one the model is known to get
        /// wrong, a point over its limit is one a change has made worse. Tighten them deliberately when the model
        /// has improved for good.
        /// </summary>
        [Then(@"the error against the (FE|2D section) reference is at most (.*)")]
        public void ThenTheErrorAgainstTheReferenceIsAtMost(string kind, string ceilingText)
        {
            double ceiling = ParseTolerance(ceilingText);

            var all = PointsOfThisFeature()
                .Where(p => p.Reference.HasValue)
                .Select(p => (computed: Get(p.Name).Deformation, reference: p.Reference!.Value, p.Name, p.InFit, p.MaxOff))
                .ToList();
            List<(string Name, string[] Members, bool InFit, double? MaxOff)>? averages;
            lock (Requested)
                AveragesOfFeature.TryGetValue(_feature.FeatureInfo.Title, out averages);
            foreach (var (name, members, inFit, maxOff) in averages ?? new())
                all.Add((members.Average(m => Get(m).Deformation), members.Average(m => Requested[m].Reference!.Value),
                    name, inFit, maxOff));
            var pairs = all.Where(t => t.InFit).ToList();
            Assert.That(pairs, Is.Not.Empty, "no measurement point of this feature carries a reference value and takes part in the fit");

            // Least squares through the origin: the scale that minimises sum (s*computed - reference)^2.
            double numerator = pairs.Sum(t => t.computed * t.reference);
            double denominator = pairs.Sum(t => t.computed * t.computed);
            Assert.That(denominator, Is.GreaterThan(0), "every computed deformation is zero - nothing to scale");
            double scale = numerator / denominator;

            double rms = Math.Sqrt(pairs.Sum(t => Math.Pow(scale * t.computed - t.reference, 2)) / pairs.Count);
            double referenceRms = Math.Sqrt(pairs.Sum(t => t.reference * t.reference) / pairs.Count);
            double error = rms / referenceRms;

            TestContext.Progress.WriteLine($"ACCURACY over {pairs.Count} points: " +
                                           $"optimal scale = {scale:F4}, RMS = {rms:E4} mm ({error:P1} of reference RMS, ceiling {ceiling:P0})");

            double Off((double computed, double reference, string Name, bool InFit, double? MaxOff) t) =>
                (scale * t.computed - t.reference) / t.reference;
            var broken = new List<string>();
            foreach (var t in all.OrderByDescending(t => Math.Abs(Off(t))))
            {
                double off = Off(t);
                bool over = t.MaxOff.HasValue && Math.Abs(off) > t.MaxOff.Value;
                string limit = t.MaxOff.HasValue ? $"max {t.MaxOff.Value,4:0%}" : "no limit";
                TestContext.Progress.WriteLine($"   {t.Name,-28} computed {t.computed:E4} scaled {scale * t.computed:E4} " +
                                               $"reference {t.reference:E4} off {off,7:+0.0%;-0.0%}  {limit}" +
                                               $"{(t.InFit ? "" : "  (not fitted)")}{(over ? "  BROKEN" : "")}");
                if (over)
                    broken.Add($"{t.Name} is off by {off:+0.0%;-0.0%} against a limit of {t.MaxOff!.Value:0%}");
            }

            Assert.Multiple(() =>
            {
                Assert.That(error, Is.LessThanOrEqualTo(ceiling),
                    $"the error against the {kind} reference has risen to {error:P1} - the per-point table above shows where");
                Assert.That(broken, Is.Empty, "points a change has moved past their own limit:" + Environment.NewLine +
                                              string.Join(Environment.NewLine, broken));
            });
        }
    }
}
