using System.Globalization;
using System.IO;
using System.Reflection;
using System.Text;

namespace StabilityAnalysis
{
    public class ParaViewExporter
    {
        public void ExportToCSV(LayerStabilityAnalysisResult result, string file, double height,int layerIndex, bool append=false)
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
            bool newFile = !File.Exists(file);
            using var writer = new StreamWriter(file, append, Encoding.UTF8);

            var header = new List<string> { "CenterX", "CenterY","CenterZ" };
            header.AddRange(stabilityProperties.Select(p => p.Name));
            header.Add("layerIndex");
            header.Add("RegionIndex");
            header.Add("PointIndex");
            header.Add("InwardNormalX");
            header.Add("InwardNormalY");
            if(newFile||!append)
                writer.WriteLine(string.Join(',', header));

            foreach (var segment in result.Stabilies)
            {
                var values = new List<string>
                {
                    segment.Center.X.ToString(CultureInfo.InvariantCulture),
                    segment.Center.Y.ToString(CultureInfo.InvariantCulture),
                    height.ToString(CultureInfo.InvariantCulture)
                };

                foreach (var property in stabilityProperties)
                {
                    var propertyValue = property.GetValue(segment.Stability);
                    values.Add(ToCsvCell(propertyValue));
                }
                values.Add(layerIndex.ToString());
                values.Add(segment.RegionIndex.ToString(CultureInfo.InvariantCulture));
                values.Add(segment.PointIndex.ToString(CultureInfo.InvariantCulture));
                values.Add(segment.InwardNormal.X.ToString(CultureInfo.InvariantCulture));
                values.Add(segment.InwardNormal.Y.ToString(CultureInfo.InvariantCulture));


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
