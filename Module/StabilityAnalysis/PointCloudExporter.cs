using System.Globalization;
using System.Text;

namespace StabilityAnalysis
{
    public class PointCloudExporter
    {
        // The columns of wholeJob.csv, one row per contour point of every analysed layer - SurfaceExporter.ReadCsv reads
        // them back by name.
        private static readonly string[] Columns =
        {
            "CenterX", "CenterY", "CenterZ", "DistanceToAnchor", "Deflection", "FullyStablePoint", "TooThin", "Unsupported",
            "LayerIndex", "RegionIndex", "PointIndex", "InwardNormalX", "InwardNormalY",
        };

        public void Export(LayerResult result, string file, double height, int layerIndex)
        {
            if (result == null)
            {
                throw new ArgumentNullException(nameof(result));
            }

            if (string.IsNullOrWhiteSpace(file))
            {
                throw new ArgumentException("CSV file path must be provided.", nameof(file));
            }

            var directory = Path.GetDirectoryName(file);
            if (!string.IsNullOrWhiteSpace(directory))
            {
                Directory.CreateDirectory(directory);
            }
            bool newFile = !File.Exists(file);
            using var writer = new StreamWriter(file, true, Encoding.UTF8);

            if (newFile)
                writer.WriteLine(string.Join(',', Columns));

            foreach (var point in result.Points)
            {
                var values = point.Stability;
                writer.WriteLine(string.Join(',', new[]
                {
                    point.Center.X.ToString(CultureInfo.InvariantCulture),
                    point.Center.Y.ToString(CultureInfo.InvariantCulture),
                    height.ToString(CultureInfo.InvariantCulture),
                    ToCsvCell(values.DistanceToAnchor),
                    ToCsvCell(values.Deflection),
                    ToCsvCell(values.FullyStablePoint),
                    ToCsvCell(values.TooThin),
                    ToCsvCell(values.Unsupported),
                    layerIndex.ToString(CultureInfo.InvariantCulture),
                    point.RegionIndex.ToString(CultureInfo.InvariantCulture),
                    point.PointIndex.ToString(CultureInfo.InvariantCulture),
                    point.InwardNormal.X.ToString(CultureInfo.InvariantCulture),
                    point.InwardNormal.Y.ToString(CultureInfo.InvariantCulture),
                }));
            }

        }

        private static string ToCsvCell(object? value)
        {
            if (value == null)
            {
                return string.Empty;
            }

            string text = value switch
            {
                IFormattable formattable => formattable.ToString(null, CultureInfo.InvariantCulture),
                _ => value.ToString() ?? string.Empty
            };

            if (text.Contains('"'))
            {
                text = text.Replace("\"", "\"\"");
            }

            if (text.Contains(',') || text.Contains('"') || text.Contains('\n') || text.Contains('\r'))
            {
                return $"\"{text}\"";
            }

            return text;
        }
    }
}
