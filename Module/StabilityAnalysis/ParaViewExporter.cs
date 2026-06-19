using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;

namespace StabilityAnalysis
{
    public class ParaViewExporter
    {
        public void ExportToCSV(LayerStabilityAnalysisResult result, string file)
        {
            if (result == null)
            {
                throw new ArgumentNullException(nameof(result));
            }

            if (string.IsNullOrWhiteSpace(file))
            {
                throw new ArgumentException("CSV file path must be provided.", nameof(file));
            }

            var stabilityProperties = typeof(StabilityValues)
                .GetProperties(BindingFlags.Public | BindingFlags.Instance)
                .Where(p => p.CanRead)
                .ToArray();

            var directory = Path.GetDirectoryName(file);
            if (!string.IsNullOrWhiteSpace(directory))
            {
                Directory.CreateDirectory(directory);
            }

            using var writer = new StreamWriter(file, false, Encoding.UTF8);

            var header = new List<string> { "CenterX", "CenterY" };
            header.AddRange(stabilityProperties.Select(p => p.Name));
            writer.WriteLine(string.Join(',', header));

            foreach (var segment in result.Stabilies)
            {
                var values = new List<string>
                {
                    segment.Center.X.ToString(CultureInfo.InvariantCulture),
                    segment.Center.Y.ToString(CultureInfo.InvariantCulture)
                };

                foreach (var property in stabilityProperties)
                {
                    var propertyValue = property.GetValue(segment.Stability);
                    values.Add(ToCsvCell(propertyValue));
                }

                writer.WriteLine(string.Join(',', values));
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
