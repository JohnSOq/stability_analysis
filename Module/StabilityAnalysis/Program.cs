using System.Diagnostics;
using StabilityAnalysis;


// The surface's height resolution in mm, when given after the STL; otherwise SurfaceExporter.DefaultHeightResolutionMm.
double HeightResolution(int index) => args.Length > index ? double.Parse(args[index], System.Globalization.CultureInfo.InvariantCulture) : 0;

if (args.Length >= 4 && args[0] == "--surface")
{
    // Map the results of an earlier run onto the part: --surface <part.stl> <wholeJob.csv> <out.vtp> [<height resolution mm>]
    SurfaceExporter.ExportFromCsv(args[1], args[2], args[3], HeightResolution(4));
    return;
}

if (args.Length <2)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder> [<part.stl> [<height resolution mm>]]");
    Console.WriteLine("       StabilityAnalysis --surface <part.stl> <wholeJob.csv> <out.vtp> [<height resolution mm>]");
    return;
}

CliFile cliFile = CliImporter.Import(args[0]);
//StabilityAnalyser analyser = new StabilityAnalyser();
ParallelStabilityAnalyser analyser = new ParallelStabilityAnalyser();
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
var result = analyser.ComputeStability(cliFile.Layers, settings, args[1]);
watch.Stop();
Console.WriteLine("compuation finished: "+watch.Elapsed);

// With the part's STL, the results painted onto its surface as well - open surface.vtp in ParaView.
if (args.Length >= 3)
{
    var analysed = Enumerable.Range(1, result.Count - 1).Where(i => result[i] != null)
        .Select(i => (cliFile.Layers[i].Height, result[i]));
    SurfaceExporter.Export(args[2], analysed, Path.Combine(args[1], "surface.vtp"), HeightResolution(3));
}
