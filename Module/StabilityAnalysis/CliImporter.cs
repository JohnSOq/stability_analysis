using System.Globalization;

namespace StabilityAnalysis;

public sealed class CliFile
{
    public string SourcePath { get; init; } = string.Empty;
    public double Units { get; init; }
    public int? DeclaredLayerCount { get; init; }
    public IReadOnlyList<PolylineLayer> Layers { get; init; } = Array.Empty<PolylineLayer>();

    public int PolylineCount => Layers.Sum(layer => layer.Polylines.Count);
}

public sealed class PolylineLayer
{
    public int RawHeight { get; init; }
    public double Height { get; init; }
    public IReadOnlyList<Polyline2D> Polylines { get; init; } = Array.Empty<Polyline2D>();
}


public static class CliImporter
{
    public static CliFile Import(string filePath)
    {
        if (string.IsNullOrWhiteSpace(filePath))
        {
            throw new ArgumentException("A CLI file path must be provided.", nameof(filePath));
        }

        if (!File.Exists(filePath))
        {
            throw new FileNotFoundException($"CLI file not found: {filePath}", filePath);
        }

        var units = 1.0;
        int? declaredLayerCount = null;
        var layers = new Dictionary<int, List<Polyline2D>>();
        int? currentLayerRawHeight = null;

        foreach (var line in File.ReadLines(filePath))
        {
            var trimmed = line.Trim();
            if (trimmed.Length == 0 || !trimmed.StartsWith("$$", StringComparison.Ordinal))
            {
                continue;
            }

            if (trimmed.StartsWith("$$UNITS/", StringComparison.Ordinal))
            {
                units = ParseDouble(trimmed.AsSpan("$$UNITS/".Length), "units");
                continue;
            }

            if (trimmed.StartsWith("$$LAYERS/", StringComparison.Ordinal))
            {
                declaredLayerCount = ParseInt(trimmed.AsSpan("$$LAYERS/".Length), "declared layer count");
                continue;
            }

            if (trimmed.StartsWith("$$LAYER/", StringComparison.Ordinal))
            {
                currentLayerRawHeight = ParseInt(trimmed.AsSpan("$$LAYER/".Length), "layer value");
                if (!layers.ContainsKey(currentLayerRawHeight.Value))
                {
                    layers[currentLayerRawHeight.Value] = new List<Polyline2D>();
                }

                continue;
            }

            if (trimmed.StartsWith("$$POLYLINE/", StringComparison.Ordinal))
            {
                if (currentLayerRawHeight is null)
                {
                    throw new FormatException("Encountered $$POLYLINE before any $$LAYER declaration.");
                }

                var polyline = ParsePolyline(trimmed.AsSpan("$$POLYLINE/".Length), units);
                layers[currentLayerRawHeight.Value].Add(polyline);
            }
        }

        var orderedLayers = layers
            .OrderBy(entry => entry.Key)
            .Select(entry => new PolylineLayer
            {
                RawHeight = entry.Key,
                Height = entry.Key * units,
                Polylines = entry.Value
            })
            .ToList();

        return new CliFile
        {
            SourcePath = filePath,
            Units = units,
            DeclaredLayerCount = declaredLayerCount,
            Layers = orderedLayers
        };
    }

    private static Polyline2D ParsePolyline(ReadOnlySpan<char> payload, double units)
    {
        var tokens = payload.ToString().Split(',', StringSplitOptions.TrimEntries | StringSplitOptions.RemoveEmptyEntries);
        if (tokens.Length < 3)
        {
            throw new FormatException($"Invalid $$POLYLINE record: {payload.ToString()}");
        }

        var id = ParseInt(tokens[0], "polyline id");
        var direction = ParseInt(tokens[1], "polyline direction");
        var pointCount = ParseInt(tokens[2], "polyline point count");

        var expectedCoordinateTokenCount = pointCount * 2;
        var actualCoordinateTokenCount = tokens.Length - 3;
        if (actualCoordinateTokenCount < expectedCoordinateTokenCount)
        {
            throw new FormatException(
                $"Invalid $$POLYLINE record. Expected {expectedCoordinateTokenCount} coordinate values, got {actualCoordinateTokenCount}.");
        }

        var points = new List<Point2D>(pointCount);
        var coordinateEnd = 3 + expectedCoordinateTokenCount;
        for (var i = 3; i < coordinateEnd; i += 2)
        {
            var rawX = ParseInt(tokens[i], "polyline x");
            var rawY = ParseInt(tokens[i + 1], "polyline y");
            points.Add(new Point2D(rawX * units, rawY * units));
        }

        return new Polyline2D
        {
            Id = id,
            Direction = direction,
            Points = points
        };
    }

    private static int ParseInt(ReadOnlySpan<char> value, string fieldName)
    {
        if (int.TryParse(value, NumberStyles.Integer, CultureInfo.InvariantCulture, out var result))
        {
            return result;
        }

        throw new FormatException($"Could not parse {fieldName} from '{value.ToString()}'.");
    }

    private static int ParseInt(string value, string fieldName)
    {
        return ParseInt(value.AsSpan(), fieldName);
    }

    private static double ParseDouble(ReadOnlySpan<char> value, string fieldName)
    {
        if (double.TryParse(value, NumberStyles.Float, CultureInfo.InvariantCulture, out var result))
        {
            return result;
        }

        throw new FormatException($"Could not parse {fieldName} from '{value.ToString()}'.");
    }
}
