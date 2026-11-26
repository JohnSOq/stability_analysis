using System.Diagnostics;
using StabilityAnalysis;


// --to-height <mm> anywhere in the arguments: analyse only the layers up to that height - for a quick check of a
// large part. The layers below are all the analysis looks at, and the whole part still places the grids, so the
// results there are those of the whole run.
double toHeight = double.PositiveInfinity;
int toHeightAt = Array.IndexOf(args, "--to-height");
if (toHeightAt >= 0 && toHeightAt + 1 < args.Length)
{
    toHeight = double.Parse(args[toHeightAt + 1], System.Globalization.CultureInfo.InvariantCulture);
    args = args.Where((_, k) => k != toHeightAt && k != toHeightAt + 1).ToArray();
}
// --from-height <mm>: analyse the points only of the layers from that height up. The layers below are still mapped,
// so with --to-height a few layers anywhere in the part give the results of the whole run.
double fromHeight = double.NegativeInfinity;
int fromHeightAt = Array.IndexOf(args, "--from-height");
if (fromHeightAt >= 0 && fromHeightAt + 1 < args.Length)
{
    fromHeight = double.Parse(args[fromHeightAt + 1], System.Globalization.CultureInfo.InvariantCulture);
    args = args.Where((_, k) => k != fromHeightAt && k != fromHeightAt + 1).ToArray();
}

// --layer-spacing <mm>: how far apart the analysed layers are; 0.1mm without it.
double layerSpacing = 0.1;
int layerSpacingAt = Array.IndexOf(args, "--layer-spacing");
if (layerSpacingAt >= 0 && layerSpacingAt + 1 < args.Length)
{
    layerSpacing = double.Parse(args[layerSpacingAt + 1], System.Globalization.CultureInfo.InvariantCulture);
    args = args.Where((_, k) => k != layerSpacingAt && k != layerSpacingAt + 1).ToArray();
}

// --fully-stable-angle <deg>: the wall angle from horizontal from which a point is fully stable; 45 without it.
double fullyStableAngle = 45;
int fullyStableAngleAt = Array.IndexOf(args, "--fully-stable-angle");
if (fullyStableAngleAt >= 0 && fullyStableAngleAt + 1 < args.Length)
{
    fullyStableAngle = double.Parse(args[fullyStableAngleAt + 1], System.Globalization.CultureInfo.InvariantCulture);
    args = args.Where((_, k) => k != fullyStableAngleAt && k != fullyStableAngleAt + 1).ToArray();
}

// --no-interior: only the contour points, not the area new since the analysed layer before inside the contour - see
// StabilityAnalysisSettings.InteriorPoints. --interior, the default now, is still accepted.
bool interior = !args.Contains("--no-interior");
args = args.Where(a => a != "--interior" && a != "--no-interior").ToArray();

// The surface's height resolution in mm, when given after the STL; otherwise SurfaceExporter.DefaultHeightResolutionMm.
double HeightResolution(int index) => args.Length > index ? double.Parse(args[index], System.Globalization.CultureInfo.InvariantCulture) : 0;

string? surfaceCli = args.Skip(4).FirstOrDefault(a => a.EndsWith(".cli", StringComparison.OrdinalIgnoreCase));
bool usage = args.Length < 2 || (args[0] == "--surface" && (args.Length < 5 || surfaceCli == null));
if (!usage && args[0] == "--surface")
{
    // Map the results of an earlier run onto the part: --surface <part.stl> <wholeJob.csv> <out.vtp> <layers.cli>
    // [<height resolution mm>]. The run's CLI tells the faces of the STL lying inside the part from those with no data.
    args = args.Where(a => a != surfaceCli).ToArray();
    SurfaceExporter.ExportFromCsv(args[1], args[2], args[3], new SurfaceExporter.LayerOutlines(CliImporter.Import(surfaceCli).Layers),
        HeightResolution(4));
    return;
}

if (usage)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder> [<part.stl> [<height resolution mm>]] [--from-height <mm>] [--to-height <mm>] [--layer-spacing <mm>] [--fully-stable-angle <deg>] [--no-interior]");
    Console.WriteLine("       StabilityAnalysis --surface <part.stl> <wholeJob.csv> <out.vtp> <layers.cli> [<height resolution mm>]");
    return;
}

StabilityAnalyser analyser = new StabilityAnalyser { AnalyseFromHeight = fromHeight };
var profile = analyser.Profile;
CliFile cliFile;
using (profile.Measure("import CLI"))
    cliFile = CliImporter.Import(args[0]);
// all of them, for the grids to lie where they do for the whole part
IReadOnlyList<PolylineLayer> layers = cliFile.Layers;
analyser.AnalyseToHeight = toHeight;
if (double.IsFinite(toHeight) || double.IsFinite(fromHeight))
    Console.WriteLine($"analysing from {fromHeight} to {toHeight} mm: " +
                      $"{layers.Count(layer => layer.Height >= fromHeight && layer.Height <= toHeight)} of {layers.Count} layers");
ProcessParameters process = new ProcessParameters
{
    PowderMeltPoolDepthMm = 0.3,
    ShrinkageSheetDepthMm = 0.1,
    Shrinkage = 0.013
};
StabilityAnalysisSettings settings = new StabilityAnalysisSettings(process, layerSpacing, 30) { InteriorPoints = interior, FullyStableWallAngleDeg = fullyStableAngle };


Console.WriteLine("computation started");
Stopwatch watch = Stopwatch.StartNew();
if (!Directory.Exists(args[1]))
{
    Directory.CreateDirectory(args[1]);
}
List<LayerResult> result;
using (profile.Measure("analysis"))
    result = analyser.ComputeStability(layers, settings, args[1]);
watch.Stop();
Console.WriteLine("compuation finished: "+watch.Elapsed);

// With the part's STL, the results painted onto its surface as well - open surface.vtp in ParaView.
if (args.Length >= 3)
{
    var analysed = Enumerable.Range(1, result.Count - 1).Where(i => result[i] != null)
        .Select(i => (layers[i].Height, result[i]));
    using (profile.Measure("surface export"))
        SurfaceExporter.Export(args[2], analysed, Path.Combine(args[1], "surface.vtp"), new SurfaceExporter.LayerOutlines(layers),
            HeightResolution(3));
}

Console.WriteLine();
Console.WriteLine(profile.Report());
