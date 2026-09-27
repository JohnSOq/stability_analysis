using System.Diagnostics;
using StabilityAnalysis;


if (args.Length <2)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder>");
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


