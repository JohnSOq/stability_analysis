using System.Diagnostics;
using StabilityAnalysis;

ClipperTests tests = new ClipperTests();
tests.RunTest();



if (args.Length <2)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli> <export_folder>");
    return;
}

CliFile cliFile = CliImporter.Import(args[0]);
StabilityAnalyser analyser = new StabilityAnalyser();
ProcessParameters process = new ProcessParameters
{
    LayerThickness = 0.06,
    MeltPoolDepth = 0.3,
    totalShrinkage = 0.013
};
StabilityAnalysisSettings settings = new StabilityAnalysisSettings(15,1,process,true);


Console.WriteLine("computation started");
Stopwatch watch = Stopwatch.StartNew();

var result = analyser.ComputeStability(cliFile.Layers,settings);
watch.Stop();
Console.WriteLine("compuation finished: "+watch.Elapsed);

if (!Directory.Exists(args[1]))
{
    Directory.CreateDirectory(args[1]);
}
ParaViewExporter exporter = new ParaViewExporter();
for (int i = 0; i < result.Count; i++)
{
    string file = args[1] + "\\layer" + i+".csv";
    exporter.ExportToCSV(result[i],file);
}