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
    /// Runs each component once and resolves measurement points against the result.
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
        private static readonly Dictionary<string, List<(double x, double y, double z, double deformation)>> Cache
            = new Dictionary<string, List<(double, double, double, double)>>();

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
                RayCount = 40,
                SanitizeLayerGeometry = false
            };
        }

        private static List<(double x, double y, double z, double deformation)> Points(string component)
        {
            lock (Lock)
            {
                if (Cache.TryGetValue(component, out var cached))
                    return cached;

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

                var layers = CliImporter.Import(job).Layers.Where((_, i) => (i + 1) % every == 0).ToList();
                string exportFolder = Path.Combine(Path.GetTempPath(), "StabilityAnalysisTest",
                    Guid.NewGuid().ToString("N"));
                Directory.CreateDirectory(exportFolder);

                List<LayerStabilityAnalysisResult> results;
                try
                {
                    results = new ParallelStabilityAnalyser().ComputeStability(layers, ReferenceSettings(), exportFolder);
                }
                finally
                {
                    try { Directory.Delete(exportFolder, true); } catch { /* best effort */ }
                }

                var flat = new List<(double, double, double, double)>();
                for (int layerIndex = 0; layerIndex < results.Count; layerIndex++)
                {
                    var layer = results[layerIndex];
                    if (layer == null)
                        continue;
                    double z = layers[layerIndex].Height;
                    foreach (var segment in layer.Stabilies)
                        flat.Add((segment.Center.X, segment.Center.Y, z, segment.Stability.ZDeformation));
                }

                Cache[component] = flat;
                return flat;
            }
        }

        public static ResolvedPoint Resolve(MeasurementPoint wanted)
        {
            var points = Points(wanted.Component);
            if (points.Count == 0)
                throw new InvalidOperationException($"component '{wanted.Component}' produced no analysis points");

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
