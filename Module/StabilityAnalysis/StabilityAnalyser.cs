using Clipper2ZLib;

namespace StabilityAnalysis;

public class StabilityAnalyser
{
    public static readonly double MmPerClipperUnit = 0.001;

    // The graded levels' spacing: down to each depth, its levels this far apart.
    internal static readonly (double depth, double step)[] LevelGrading = { (1.0, 0.1), (2.0, 0.2), (6.0, 0.3), (100.0, 0.5) };
    /// <summary>Where the run spends its time, stage by stage - see PerformanceProfile.</summary>
    public PerformanceProfile Profile { get; } = new();

    /// <summary>
    /// Only the analysed layers from this height up to AnalyseToHeight get their points analysed, mm. Those below are
    /// still taken into the depth map and the curved path field, and the layers above still place their grids, so the
    /// results are those of the whole run - for a quick look at a few layers of a large part. The others are left
    /// null and not exported.
    /// </summary>
    public double AnalyseFromHeight { get; set; } = double.NegativeInfinity;

    /// <summary>The highest layer analysed, mm - see AnalyseFromHeight. Nothing above it is mapped.</summary>
    public double AnalyseToHeight { get; set; } = double.PositiveInfinity;

    /// <summary>
    /// Where set, only the analysed layers within one of these heights, mm, ends included, get their points analysed -
    /// as AnalyseFromHeight, but several stretches of a part in one run; within AnalyseFromHeight and AnalyseToHeight.
    /// The layers between still go into the depth map and the curved path field, so the results are those of the whole
    /// run. Null, the default, for every analysed layer.
    /// </summary>
    public IReadOnlyList<(double From, double To)>? AnalyseHeights { get; set; }

    public List<LayerResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisSettings settings, string folder)
    {

        List<Paths64> ClipperLayers = layers.Select(CreateClipperPaths).ToList();

        // Layer thickness comes from the slices themselves rather than a process setting: it is the gap to
        // the layer below, and for the first layer its own height above the plate. Taking it per layer means
        // a build with varying thickness needs no special handling, and the tracker's depths stay exact
        // instead of accumulating rounding from a repeated nominal step.
        double[] layerThicknesses = new double[layers.Count];
        for (int i = 0; i < layers.Count; i++)
            layerThicknesses[i] = i == 0 ? layers[0].Height : layers[i].Height - layers[i - 1].Height;
        if (layerThicknesses[0] <= 0 && layers.Count > 1)
            layerThicknesses[0] = layerThicknesses[1]; //a first slice sitting on z=0 carries no height of its own

        var gradedLevels = new GradedLevels(ClipperLayers, layerThicknesses, settings.MaxProbeDepthMm, LevelGrading.ToList());

        LayerResult[] stabilityResults = new LayerResult[layers.Count];
        stabilityResults[0] = new LayerResult(new List<PointResult>()); //first layer is always stable

        string allLayersFile = folder + "\\wholeJob.csv";
        File.Delete(allLayersFile);
        int layerStep = (int)Math.Max(1,Math.Round(settings.AnalysisLayerSpacingMm / layerThicknesses[0]));

        var analysedLayers = new List<int>();
        for (int i = 1; i < layers.Count; i++)
        {
            if (i%layerStep==0)//
                analysedLayers.Add(i);
        }

        new LayerSweep(Profile, AnalyseFromHeight, AnalyseToHeight, AnalyseHeights)
            .Run(layers, ClipperLayers, gradedLevels, analysedLayers, settings, stabilityResults);
        Console.WriteLine($"writing {allLayersFile} ...");
        using (Profile.Measure("point cloud export"))
        {
            PointCloudExporter exporter = new PointCloudExporter();
            foreach (int i in analysedLayers.Where(k => stabilityResults[k] != null))
                exporter.Export(stabilityResults[i], allLayersFile, layers[i].Height, i);
        }
        return stabilityResults.ToList();
    }

    private Paths64 CreateClipperPaths(PolylineLayer layer)
    {
        List<Path64> paths = new List<Path64>();
        foreach (var layerPolyline in layer.Polylines)
        {
            List<Point64> points = new List<Point64>();
            foreach (var point in layerPolyline.Points)
            {
                points.Add(new Point64(point.X / MmPerClipperUnit, point.Y / MmPerClipperUnit));
            }

            paths.Add(new Path64(points));
        }

        return new Paths64(paths);
    }
}
