using System.Diagnostics;
using StabilityAnalysis;


// --to-height <mm> anywhere in the arguments: analyse only the layers up to that height - for a quick check of a
// large part. The layers below are all the analysis looks at, so the results there are those of the whole run.
double toHeight = double.PositiveInfinity;
int toHeightAt = Array.IndexOf(args, "--to-height");
if (toHeightAt >= 0 && toHeightAt + 1 < args.Length)
{
    toHeight = double.Parse(args[toHeightAt + 1], System.Globalization.CultureInfo.InvariantCulture);
    args = args.Where((_, k) => k != toHeightAt && k != toHeightAt + 1).ToArray();
}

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
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder> [<part.stl> [<height resolution mm>]] [--to-height <mm>]");
    Console.WriteLine("       StabilityAnalysis --surface <part.stl> <wholeJob.csv> <out.vtp> [<height resolution mm>] [<layers.cli>]");
    return;
}

//StabilityAnalyser analyser = new StabilityAnalyser();
ParallelStabilityAnalyser analyser = new ParallelStabilityAnalyser();
var profile = analyser.Profile;
CliFile cliFile;
using (profile.Measure("import CLI"))
    cliFile = CliImporter.Import(args[0]);
IReadOnlyList<PolylineLayer> layers = cliFile.Layers.TakeWhile(layer => layer.Height <= toHeight).ToList();
if (layers.Count < cliFile.Layers.Count)
    Console.WriteLine($"analysing up to {toHeight} mm: {layers.Count} of {cliFile.Layers.Count} layers");
ProcessParameters process = new ProcessParameters
{
    PowderMeltPoolDepth = 0.3,
    SolidMeltPoolDepths = 0.1,
    totalShrinkage = 0.013
};
StabilityAnalysisSettings settings = new StabilityAnalysisSettings(1,process,1000,0.1,30,100, StabilityAnalysisType.DepthGrid);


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
