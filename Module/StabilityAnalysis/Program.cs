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

// --interior: the area new since the analysed layer before is analysed inside the contour too - see
// StabilityAnalysisSettings.InteriorPoints.
bool interior = args.Contains("--interior");
args = args.Where(a => a != "--interior").ToArray();

// --no-thin-walls: a point failing the fully-stable test is not tested again halfway in - see
// StabilityAnalysisSettings.ThinWallStableProbe.
bool thinWalls = !args.Contains("--no-thin-walls");
args = args.Where(a => a != "--no-thin-walls").ToArray();

// --own-part-gaps: the gap rule for switch options looks at the point's own part only, and its curl cap stops where the
// ray leaves the top layer and its hull - see StabilityAnalysisSettings.OwnPartGapRule.
bool ownPartGaps = args.Contains("--own-part-gaps");
args = args.Where(a => a != "--own-part-gaps").ToArray();

// The surface's height resolution in mm, when given after the STL; otherwise SurfaceExporter.DefaultHeightResolutionMm.
double HeightResolution(int index) => args.Length > index ? double.Parse(args[index], System.Globalization.CultureInfo.InvariantCulture) : 0;

if (args.Length >= 4 && args[0] == "--surface")
{
    // Map the results of an earlier run onto the part: --surface <part.stl> <wholeJob.csv> <out.vtp> [<height resolution mm>]
    // [<layers.cli>]. With the run's CLI, the faces of the STL lying inside the part are told from those with no data.
    string? cli = args.Skip(4).FirstOrDefault(a => a.EndsWith(".cli", StringComparison.OrdinalIgnoreCase));
    args = args.Where(a => a != cli).ToArray();
    var outlines = cli != null ? new SurfaceExporter.LayerOutlines(CliImporter.Import(cli).Layers) : null;
    SurfaceExporter.ExportFromCsv(args[1], args[2], args[3], HeightResolution(4), outlines);
    return;
}

if (args.Length <2)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder> [<part.stl> [<height resolution mm>]] [--from-height <mm>] [--to-height <mm>] [--interior] [--no-thin-walls] [--own-part-gaps]");
    Console.WriteLine("       StabilityAnalysis --surface <part.stl> <wholeJob.csv> <out.vtp> [<height resolution mm>] [<layers.cli>]");
    return;
}

ParallelStabilityAnalyser analyser = new ParallelStabilityAnalyser { AnalyseFromHeight = fromHeight };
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
    PowderMeltPoolDepth = 0.3,
    SolidMeltPoolDepths = 0.1,
    totalShrinkage = 0.013
};
StabilityAnalysisSettings settings = new StabilityAnalysisSettings(1,process,1000,0.1,30) { InteriorPoints = interior, ThinWallStableProbe = thinWalls, OwnPartGapRule = ownPartGaps };


Console.WriteLine("computation started");
Stopwatch watch = Stopwatch.StartNew();
if (!Directory.Exists(args[1]))
{
    Directory.CreateDirectory(args[1]);
}
List<LayerStabilityAnalysisResult> result;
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
        SurfaceExporter.Export(args[2], analysed, Path.Combine(args[1], "surface.vtp"), HeightResolution(3),
            new SurfaceExporter.LayerOutlines(layers));
}

Console.WriteLine();
Console.WriteLine(profile.Report());
