using Clipper2ZLib;
using StabilityAnalysis;
using System;
using System.Collections.Generic;
using System.Collections.Specialized;
using System.ComponentModel.DataAnnotations;
using System.ComponentModel.Design;
using System.Diagnostics;
using System.Linq;
using System.Reflection;
using System.Text;
using System.Threading.Tasks;

public class ParallelStabilityAnalyser
{
    public static readonly double Accuracy = 0.001;
    SimplifiedRayCaster _rayCaster = new SimplifiedRayCaster(Accuracy);
    public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisSettings settings, string folder)
    {

        List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l)).ToList();

        LayerIntersectionTracker intersectionTracker = new LayerIntersectionTracker(2, new List<(double, double)> { (0.5, 0.059) });

        LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
        stabilityResults[0] = new LayerStabilityAnalysisResult(new List<SegmentStability>()); //first layer is always stable
        intersectionTracker.InitBucket(ClipperLayers[0], settings.ProcessParameters.LayerThickness);

        for (int i = 1; i < layers.Count; i++)
        {
            intersectionTracker.UpdateBucket(ClipperLayers[i], settings.ProcessParameters.LayerThickness);
            var relevantLayers = intersectionTracker.GetDepthLayerBucket();
            stabilityResults[i] = ComputeSegmentedSpiderCantileverStabilityForLayer(relevantLayers, settings, i);//ComputeSegmentedCantileverStabilityForLayer(relevantLayers, settings, i);//ComputeCantileverSpiderStabilityForLayer(relevantLayers, settings, i);
            Console.WriteLine(stabilityResults.Where(r => r != null).Count());

            ParaViewExporter exporter = new ParaViewExporter();
            string file = folder + "\\layer" + i + ".csv";
            exporter.ExportToCSV(stabilityResults[i], file);
        }

        return stabilityResults.ToList();
    }
    private LayerStabilityAnalysisResult ComputeSegmentedSpiderCantileverStabilityForLayer(List<(double, Paths64)> depthLayers, StabilityAnalysisSettings settings, int layerIndex)
    {

        var topLayerRegions = LayerRegion.CreateConnectionRegions(depthLayers.Last().Item2);
        RayCantileverAnalyser analyser = new RayCantileverAnalyser();

        // ---- Phase 1 (per region, sequential): contour analysis points + the cheap "already fully stable"
        //      check. This is pointwise and cheap relative to the ray casting below. ----
        var perRegion = new List<(LayerRegion region,
                                  List<(Point64 rayCenter, Point64 rayDirection)> rays,
                                  SegmentStability[] values,
                                  List<(Point64 analysisPoint, int rayIndex)> analysisPoints)>(topLayerRegions.Count);

        foreach (LayerRegion topLayerRegion in topLayerRegions)
        {
            //Compute contour points and inner normal at those points
            List<(Point64 rayCenter, Point64 rayDirection)> rays =
                new List<(Point64 rayCenter, Point64 rayDirection)>();
            foreach (var path in topLayerRegion.ContourAndHoles)
            {
                for (int i = 0; i < path.Count - 1; i++) //go through all segments of the contour
                {
                    //compute center of segment and inwards normal direction
                    GetAnalysisPoints(path, i, out var segmentCenters, 0, 1);
                    var pointDirectionContour = segmentCenters.Select(c => (c.Item1, c.Item2));
                    rays.AddRange(pointDirectionContour);
                }
            }

            SegmentStability[] stabilityRegionValues = new SegmentStability[rays.Count];

            //preliminary per-ray check: rays that are already fully stable get resolved directly; everything
            //else is collected (with its original ray index) so the ray casts can be batched across the set.
            var analysisPoints = new List<(Point64 analysisPoint, int rayIndex)>();
            for (int i = 0; i < rays.Count; i++)
            {
                var (origin, inwardNormal) = rays[i];
                var analysisPoint = _rayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint(origin, inwardNormal, depthLayers, topLayerRegion, 0.3, 0.1, out bool fullyStablePoint, out bool structureTooThin);
                if (fullyStablePoint)
                {
                    stabilityRegionValues[i] = ComputeStability(analysisPoint, 0, 0, 0, 0);
                }
                else
                {
                    analysisPoints.Add((analysisPoint, i));
                }
            }

            perRegion.Add((topLayerRegion, rays, stabilityRegionValues, analysisPoints));
        }

        // ---- Phase 2: the expensive batched ray casting (steps 2-5), for every region of this layer, run as
        //      ONE flat parallel loop.
        //
        //      Each work item is a partition of one region's analysis points. Two competing effects set the
        //      partition size: a partition is the unit of batching (bigger = fewer Clipper Execute calls, and
        //      crucially the depth-layer mid-search loop runs once per partition rather than once per point),
        //      but it is also the unit of parallelism (smaller = better core utilisation). Flattening across
        //      regions matters because this part typically has only a handful of regions per layer: with a
        //      separate Parallel.For per region, every region boundary was a thread barrier and small regions
        //      could not overlap with large ones. One flat loop removes those barriers and lets a big region's
        //      partitions run alongside the rest.
        //
        //      Round-robin partitioning (rather than contiguous slices) spreads spatially-adjacent points -
        //      which tend to share a StableDepth and similar workload - evenly across partitions.
        var workItems = new List<(int regionIndex, List<(Point64 analysisPoint, int rayIndex)> points)>();
        foreach (var (regionIndex, entry) in perRegion.Select((e, ix) => (ix, e)))
        {
            int count = entry.analysisPoints.Count;
            if (count == 0)
                continue;

            int partitionCount = Math.Clamp(count / PointsPerPartition, 1, Environment.ProcessorCount);
            if (partitionCount == 1)
            {
                workItems.Add((regionIndex, entry.analysisPoints));
                continue;
            }

            var partitions = new List<(Point64, int)>[partitionCount];
            for (int p = 0; p < partitionCount; p++)
                partitions[p] = new List<(Point64, int)>(count / partitionCount + 1);
            for (int k = 0; k < count; k++)
                partitions[k % partitionCount].Add(entry.analysisPoints[k]);

            foreach (var partition in partitions)
                workItems.Add((regionIndex, partition));
        }

        // Longest-first so big partitions start early and short ones fill the tail, rather than a long
        // partition being picked up last and leaving every other core idle while it finishes.
        workItems.Sort((a, b) => b.points.Count.CompareTo(a.points.Count));

        Parallel.ForEach(workItems, item =>
        {
            var entry = perRegion[item.regionIndex];
            ProcessAnalysisPoints(item.points, entry.rays, depthLayers, entry.region, settings, analyser, entry.values);
        });

        // ---- Phase 3: concatenate in region order (matches the original sequential region iteration). ----
        List<SegmentStability> stabilityValues = new List<SegmentStability>();
        foreach (var entry in perRegion)
            stabilityValues.AddRange(entry.values);

        return new LayerStabilityAnalysisResult(stabilityValues.ToList());
    }

    // Analysis points per parallel work item; see the Phase 2 comment for the batching/parallelism tradeoff.
    // Tuned by sweeping the full 208-layer benchmark.
    private const int PointsPerPartition = 4;

    // Steps 2-5 of ComputeSegmentedSpiderCantileverStabilityForLayer for one group of analysis points:
    // batched local-cantilever ray casts, filtering to the rays reaching each point's own max rank, batched
    // factorization, then deflection + stability per point written back into stabilityRegionValues (safe to
    // call concurrently for disjoint point groups, since each point's rayIndex is unique within a region).
    private void ProcessAnalysisPoints(List<(Point64 analysisPoint, int rayIndex)> points, List<(Point64 rayCenter, Point64 rayDirection)> rays,
        List<(double, Paths64)> depthLayers, LayerRegion topLayerRegion, StabilityAnalysisSettings settings, RayCantileverAnalyser analyser,
        SegmentStability[] stabilityRegionValues)
    {
        if (points.Count == 0)
            return;

        var raysInAllDirections = _rayCaster.ComputeRankedRaysInAllDirections(points.Select(t => t.analysisPoint).ToList(), depthLayers, topLayerRegion, 200, 40, settings);

        var selectedRaysAtTip = new List<RankedRayCastResult>(raysInAllDirections.Count);
        for (int k = 0; k < raysInAllDirections.Count; k++)
        {
            RankedRayCastResult ray = raysInAllDirections[k];
            double maxDepth = ray.StableDepth;
            var raysForCantilevers = ray.Rays.Where(r => r.MaxDepth == maxDepth);
            selectedRaysAtTip.Add(new RankedRayCastResult(raysForCantilevers.ToList(), ray.rayCastOrigin, maxDepth));
        }

        var factorizedRayResults = _rayCaster.FactorizeRankedRayCastResut(selectedRaysAtTip, topLayerRegion, depthLayers, 40, 200, 0);

        for (int k = 0; k < points.Count; k++)
        {
            var (analysisPoint, i) = points[k];
            var (origin, _) = rays[i];
            var factorizedRays = factorizedRayResults[k];

            var contourOffset = Math.Sqrt(Clipper.DistanceSqr(analysisPoint, origin)) * Accuracy;
            double deflection = analyser.ComputeDeflection(factorizedRays, settings, contourOffset);
            if (double.IsNaN(deflection))
            {
                bool fix = true;
            }
            stabilityRegionValues[i] = ComputeStability(origin, deflection, factorizedRays.Rays.Min(r => r.ClosestMaxDepthIntersection), 0, 0);
        }
    }




    private SegmentStability ComputeStability(Point64 origin, double deformation, double shortestDistanceToMid, double distanceToContour, double inwardDistanceToMid)
    {

        Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };

        StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0, deformation, inwardDistanceToMid, false, false, false);
        return new SegmentStability(center, stabilityValues);
    }

    //compute analysis points for the i-th segment of the path, where the spacing between points is approximately spacing and there is an inward offset from the contour
    private static void GetAnalysisPoints(Path64 path, int i, out List<(Point64, Point64)> originsAndNormals, double offset, double spacing)
    {
        if (Clipper.DistanceSqr(path[i], path[i + 1]) < 3)
        {
            originsAndNormals = new List<(Point64, Point64)>();
            return;
        }

        double sdx = path[i + 1].X - path[i].X;
        double sdy = path[i + 1].Y - path[i].Y;
        double segmentLength = Math.Sqrt(sdx * sdx + sdy * sdy);

        int rayCount = (int)Math.Round(segmentLength * Accuracy / spacing);

        originsAndNormals = new List<(Point64, Point64)>();
        Point64 normalDirection = new Point64(path[i].Y - path[i + 1].Y, path[i + 1].X - path[i].X);
        double dx = normalDirection.X;
        double dy = normalDirection.Y;
        double length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
        Point64 inwardNormal = Normalize(normalDirection);
        var step = new Point64(normalDirection, offset / length);

        for (int j = 0; j < rayCount; j++)
        {
            double s = (j + 1.0) / (rayCount + 1.0);
            Point64 origin = new Point64(path[i].X + s * sdx, path[i].Y + s * sdy);
            originsAndNormals.Add((origin + step, inwardNormal));
        }

        //final point is at end of segment (cornerpoint)
        int indexNextSegmentEnd = (i + 2);
        if (indexNextSegmentEnd == path.Count)
            indexNextSegmentEnd = 1; //in our case the last and the first point of a path are identical.

        normalDirection = new Point64(path[i + 1].Y - path[indexNextSegmentEnd].Y, path[indexNextSegmentEnd].X - path[i + 1].X);
        normalDirection = Normalize(normalDirection);
        Point64 cornerNormal = Normalize(inwardNormal + normalDirection);
        originsAndNormals.Add((path[i + 1], cornerNormal));
    }

    private static Point64 Normalize(Point64 vector)
    {
        var dx = vector.X;
        var dy = vector.Y;
        var length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
        return new Point64(vector, 1.0 / length);
    }

    private Paths64 CreateClipperPaths(PolylineLayer layer)
    {
        List<Path64> paths = new List<Path64>();
        foreach (var layerPolyline in layer.Polylines)
        {
            List<Point64> points = new List<Point64>();
            foreach (var point in layerPolyline.Points)
            {
                points.Add(new Point64((long)(point.X / Accuracy), (long)(point.Y / Accuracy)));
            }

            paths.Add(new Path64(points));
        }
        return new Paths64(paths);
    }

}





