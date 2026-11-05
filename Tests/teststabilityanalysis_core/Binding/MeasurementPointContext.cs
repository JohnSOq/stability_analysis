using System.Reflection;
using System.Text.RegularExpressions;
using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    /// <summary>A point we care about, addressed by where it is rather than by any index.</summary>
    public sealed class MeasurementPoint
    {
        public string Name;
        public string Component;
        public double X, Y, Z;

        /// <summary>Deformation measured by FE for this point, or null when none has been supplied.</summary>
        public double? Reference;

        /// <summary>
        /// Whether the point takes part in fitting the scale and in the overall error. Corners and cut ends do
        /// not - FE gives them a higher deflection than real builds show - but are still held to MaxOff.
        /// </summary>
        public bool InFit = true;

        /// <summary>How far, as a fraction of the reference, the scaled value may lie from it; null for no limit.</summary>
        public double? MaxOff;
    }

    public sealed class ResolvedPoint
    {
        public MeasurementPoint Requested;
        public double Deformation;
        public double DistanceToRequested;
        public double X, Y, Z;
    }

    /// <summary>
    /// Runs each component - the layers around the heights asked of it - and resolves measurement points against the result.
    ///
    /// Points are addressed by coordinate, never by region or point index: those are assigned per layer by
    /// the connected-component walk and the contour sampler, so they move whenever anything upstream of them
    /// changes, and a test keyed on them silently starts measuring a different place. A coordinate stays put.
    /// </summary>
    public static class Analysed
    {
        /// <summary>
        /// How far the nearest analysis point may sit from a requested coordinate. Contour points are sampled
        /// about 2mm apart, so up to a millimetre in plane is ordinary; anything beyond this means the point
        /// was never analysed - it fell on a fully stable stretch, or the geometry moved - and binding to
        /// whatever happens to be closest would quietly measure the wrong place.
        /// </summary>
        public const double MaxMatchDistanceMm = 1.5;

        private static readonly object Lock = new object();

        /// <summary>
        /// How far above and below a requested height the layers are analysed at first, mm: the analysed layers next to
        /// it. Where the nearest point found lies further off than the stretch analysed around it reaches, the stretch is
        /// widened to that distance and the point looked for again, so it is the nearest of the whole part's.
        /// </summary>
        private const double NearMarginMm = 0.15;

        /// <summary>
        /// Every analysed layer of every component, as before 2026-11-05: set STABILITY_TEST_WHOLE_PARTS to compare. By
        /// default only the layers around the requested heights are analysed - see ComponentRun.
        /// </summary>
        private static readonly bool WholeParts = Environment.GetEnvironmentVariable("STABILITY_TEST_WHOLE_PARTS") != null;

        /// <summary>
        /// A component's layers and the points analysed on it so far, with the heights they were analysed over. One run
        /// takes the stretches around every height requested of the component by then - the tables register theirs
        /// before any is resolved - so a component is usually analysed once; a run of its own only for a point requested
        /// later, or one whose nearest point lies outside its stretch. Each run maps the whole part up to its highest
        /// stretch: the results are those of the whole run (see ReducedAnalysisTests).
        /// </summary>
        private sealed class ComponentRun
        {
            public List<PolylineLayer> Layers = null!;
            public readonly List<(double From, double To)> Covered = new();
            public readonly List<(double x, double y, double z, double deformation)> Points = new();
        }

        private static readonly Dictionary<string, ComponentRun> Runs = new Dictionary<string, ComponentRun>();
        private static readonly Dictionary<string, List<double>> ExpectedHeights = new Dictionary<string, List<double>>();

        /// <summary>A point a table names: its height is taken along when its component is first analysed.</summary>
        public static void Expect(MeasurementPoint point)
        {
            lock (Lock)
            {
                if (!ExpectedHeights.TryGetValue(point.Component, out var heights))
                    ExpectedHeights[point.Component] = heights = new List<double>();
                heights.Add(point.Z);
            }
        }

        /// <summary>
        /// The settings every component is analysed with. Stated here rather than taken from Program.cs so a
        /// change there cannot silently redefine what this test compares against; a new default has to be
        /// copied in deliberately. The depth grid caster is the one that goes into production; DepthGridTests
        /// check that it reproduces the polygon caster.
        /// </summary>
        public static StabilityAnalysisSettings ReferenceSettings()
        {
            var process = new ProcessParameters
            {
                PowderMeltPoolDepth = 0.3,
                SolidMeltPoolDepths = 0.1,
                totalShrinkage = 0.013
            };

            return new StabilityAnalysisSettings(midDeformationScale: 1, process, anchorDistanceCapMm: 1000.0,0.1,30)
            {
                RayCount = 40
            };
        }

        /// <summary>A component's layers: <name>.cli, or that file thinned.</summary>
        private static List<PolylineLayer> LayersOf(string component)
        {
            // All components live as <name>.cli in one folder, so adding one is dropping a file in and
            // naming it in the table. "<name> every 2nd layer" is the same file with only every second layer
            // kept - the part sliced twice as thick, without a file of its own (see SliceThickness.feature).
            var thinned = Regex.Match(component, @"^(.+) every (\d+)(?:st|nd|rd|th) layer$");
            string file = thinned.Success ? thinned.Groups[1].Value : component;
            int every = thinned.Success ? int.Parse(thinned.Groups[2].Value) : 1;
            string job = Path.Combine(Path.GetDirectoryName(Assembly.GetExecutingAssembly().Location)!,
                "TestData", "Components", file + ".cli");
            if (!File.Exists(job))
                throw new FileNotFoundException($"component '{component}' has no job at {job}");
            return CliImporter.Import(job).Layers.Where((_, i) => (i + 1) % every == 0).ToList();
        }

        /// <summary>
        /// A component's layers analysed - all of them, or only those within the given heights - as the points of
        /// those layers: x, y, the layer's height and the deformation.
        /// </summary>
        public static List<(double x, double y, double z, double deformation)> AnalysePoints(List<PolylineLayer> layers,
            IReadOnlyList<(double From, double To)>? heights, StabilityAnalysisSettings? settings = null)
        {
            string exportFolder = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest", Guid.NewGuid().ToString("N"));
            Directory.CreateDirectory(exportFolder);
            List<LayerStabilityAnalysisResult> results;
            try
            {
                var analyser = new ParallelStabilityAnalyser();
                if (heights != null)
                {
                    analyser.AnalyseHeights = heights;
                    analyser.AnalyseToHeight = heights.Max(h => h.To);
                }
                results = analyser.ComputeStability(layers, settings ?? ReferenceSettings(), exportFolder);
            }
            finally
            {
                try { Directory.Delete(exportFolder, true); } catch { /* best effort */ }
            }

            var flat = new List<(double, double, double, double)>();
            for (int layerIndex = 1; layerIndex < results.Count; layerIndex++) // the first layer is never analysed
            {
                var layer = results[layerIndex];
                if (layer == null)
                    continue;
                double z = layers[layerIndex].Height;
                foreach (var segment in layer.Stabilies)
                    flat.Add((segment.Center.X, segment.Center.Y, z, segment.Stability.ZDeformation));
            }
            return flat;
        }

        // Whether the heights from..to lie within what has been analysed, its stretches joined where they meet.
        private static bool IsCovered(List<(double From, double To)> covered, double from, double to)
        {
            double reach = double.NegativeInfinity;
            foreach (var (f, t) in covered.OrderBy(c => c.From))
            {
                if (f > Math.Max(reach, from))
                    break;
                reach = Math.Max(reach, t);
                if (reach >= to)
                    return true;
            }
            return false;
        }

        // The points of a component analysed at least over z - margin to z + margin, and around every height requested
        // of it not yet analysed.
        private static List<(double x, double y, double z, double deformation)> Points(string component, double z, double margin)
        {
            lock (Lock)
            {
                if (!Runs.TryGetValue(component, out var run))
                    Runs[component] = run = new ComponentRun { Layers = LayersOf(component) };
                if (WholeParts)
                {
                    if (run.Covered.Count == 0)
                    {
                        run.Points.AddRange(AnalysePoints(run.Layers, null));
                        run.Covered.Add((double.NegativeInfinity, double.PositiveInfinity));
                    }
                    return run.Points;
                }
                if (IsCovered(run.Covered, z - margin, z + margin))
                    return run.Points;

                var wanted = new List<(double From, double To)> { (z - margin, z + margin) };
                if (ExpectedHeights.TryGetValue(component, out var heights))
                    wanted.AddRange(heights.Where(h => !IsCovered(run.Covered, h - NearMarginMm, h + NearMarginMm))
                        .Select(h => (h - NearMarginMm, h + NearMarginMm)));
                run.Points.AddRange(AnalysePoints(run.Layers, wanted));
                run.Covered.AddRange(wanted);
                return run.Points;
            }
        }

        private static ((double x, double y, double z, double deformation) best, double sqr) Nearest(MeasurementPoint wanted,
            List<(double x, double y, double z, double deformation)> points)
        {
            double bestSqr = double.MaxValue;
            (double x, double y, double z, double deformation) best = default;
            foreach (var p in points)
            {
                double dx = p.x - wanted.X, dy = p.y - wanted.Y, dz = p.z - wanted.Z;
                double sqr = dx * dx + dy * dy + dz * dz;
                if (sqr >= bestSqr)
                    continue;
                bestSqr = sqr;
                best = p;
            }
            return (best, bestSqr);
        }

        public static ResolvedPoint Resolve(MeasurementPoint wanted)
        {
            var (best, bestSqr) = Nearest(wanted, Points(wanted.Component, wanted.Z, NearMarginMm));
            // every point nearer than the one found lies within its distance above or below the requested height: once
            // that is analysed, the nearest found is the nearest of the whole part. Beyond the match distance it fails
            // anyway, but is still looked for as far.
            double reach = Math.Min(Math.Sqrt(bestSqr), MaxMatchDistanceMm + NearMarginMm);
            if (reach > NearMarginMm)
                (best, bestSqr) = Nearest(wanted, Points(wanted.Component, wanted.Z, reach));
            if (bestSqr == double.MaxValue)
                throw new InvalidOperationException($"component '{wanted.Component}' produced no analysis points near z {wanted.Z}");

            return new ResolvedPoint
            {
                Requested = wanted,
                Deformation = best.deformation,
                DistanceToRequested = Math.Sqrt(bestSqr),
                X = best.x,
                Y = best.y,
                Z = best.z
            };
        }
    }
}
