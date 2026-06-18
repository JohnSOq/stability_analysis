using StabilityAnalysis;

if (args.Length == 0)
{
    Console.WriteLine("Usage: StabilityAnalysis <path-to-file.cli>");
    return;
}

var cliFile = CliImporter.Import(args[0]);

Console.WriteLine($"File: {cliFile.SourcePath}");
Console.WriteLine($"Units: {cliFile.Units}");
Console.WriteLine($"Declared layers: {cliFile.DeclaredLayerCount?.ToString() ?? "n/a"}");
Console.WriteLine($"Imported layers: {cliFile.Layers.Count}");
Console.WriteLine($"Imported polylines: {cliFile.PolylineCount}");

if (cliFile.Layers.Count > 0)
{
    PolylineLayer minLayer = cliFile.Layers[0];
    PolylineLayer maxLayer = cliFile.Layers[^1];
    Console.WriteLine($"Layer range: {minLayer.RawHeight} ({minLayer.Height}) -> {maxLayer.RawHeight} ({maxLayer.Height})");
}
