using Clipper2Lib;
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

namespace StabilityAnalysis
{
    public class StabilityAnalyser
    {
        public static readonly double Accuracy = 0.001;
        public static readonly int MaxRankDownFace = 16; //we will look at MaxRankDownFace+1 layers. the very first layer is the contour of the mid region...
        public static readonly int MaxUnstableRank = 5;
        SimplifiedRayCaster _rayCaster = new SimplifiedRayCaster(Accuracy);
        public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, StabilityAnalysisSettings settings, string folder)
        {

            List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l)).ToList();

            LayerIntersectionTracker intersectionTracker = new LayerIntersectionTracker(MaxRankDownFace);

            LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
            stabilityResults[0] = new LayerStabilityAnalysisResult(new List<SegmentStability>()); //first layer is always stable
            intersectionTracker.UpdateBucket(ClipperLayers[0]);
            
            for (int i = 1; i < layers.Count; i++)
            {
                intersectionTracker.UpdateBucket(ClipperLayers[i]);
                var relevantLayers = intersectionTracker.GetPaddedLayerBucket();
                stabilityResults[i] = ComputeSegmentedSpiderCantileverStabilityForLayer(relevantLayers, settings, i);//ComputeSegmentedCantileverStabilityForLayer(relevantLayers, settings, i);//ComputeCantileverSpiderStabilityForLayer(relevantLayers, settings, i);
                Console.WriteLine(stabilityResults.Where(r=>r!=null).Count());

                ParaViewExporter exporter = new ParaViewExporter();
                string file = folder + "\\layer" + i + ".csv";
                exporter.ExportToCSV(stabilityResults[i], file);
            }

            return stabilityResults.ToList();
        }

        private LayerStabilityAnalysisResult ComputeCantileverSpiderStabilityForLayer(List<Paths64> layers,StabilityAnalysisSettings settings, int layerIndex)
        {
            SimplifiedRayCaster rayCaster = new SimplifiedRayCaster(Accuracy);
            
            var topLayerRegions = LayerRegion.CreateConnectionRegions(layers.Last());
            List<SegmentStability> stabilityValues = new List<SegmentStability>();

            int pointCount = 0;

            foreach (LayerRegion topLayerRegion in topLayerRegions)
            {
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

                //Parallel.For(0,rays.Count, i =>
                for (int i = 0; i < rays.Count; i++)
                {
                    var (origin, inwardNormal) = rays[i];
                    var analysisPoint = rayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint(origin, inwardNormal, layers, topLayerRegion, 0.2, MaxUnstableRank, out bool fullyStablePoint, out bool structureTooThin);
                    

                    if (fullyStablePoint || structureTooThin)
                    {
                        stabilityRegionValues[i] = new SegmentStability(
                            new Point2D(origin.X * Accuracy, origin.Y * Accuracy),
                            new StabilityValues(0, 0, 0, 0, 0, fullyStablePoint, structureTooThin, false));
                    }
                    else
                    {
                        RankedRayCastResult RayCastResult = rayCaster.ComputeRankedRaysInAllDirections(analysisPoint, layers, topLayerRegion, 200, 40, settings);
                        RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                        double deformation = analyser.ComputeDeflection(RayCastResult.Rays, settings);
                        stabilityRegionValues[i] = ComputeStability(analysisPoint, deformation, 0,0,0);
                    }

                    pointCount++;
                }//);
                stabilityValues.AddRange(stabilityRegionValues);
            }

            

            
            return new LayerStabilityAnalysisResult(stabilityValues.ToList());
        }

        private LayerStabilityAnalysisResult ComputeSegmentedCantileverStabilityForLayer(List<Paths64> layers, StabilityAnalysisSettings settings, int layerIndex)
        {
            
            var topLayerRegions = LayerRegion.CreateConnectionRegions(layers.Last());
            List<SegmentStability> stabilityValues = new List<SegmentStability>();

            int pointCount = 0;

            foreach (LayerRegion topLayerRegion in topLayerRegions)
            {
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

                //Parallel.For(0, rays.Count, i =>
                for (int i = 0; i < rays.Count; i++)

                {
                    int globalIndex = stabilityValues.Count + i;
                    if (layerIndex == 11 && globalIndex == 223)
                    {
                        bool debugPoint = true;
                    }

                    
                    //Step 1: compute the main ray (currently in inwards direction
                    var (origin, inwardNormal) = rays[i];
                    
                        double inwardDirection = Math.Atan2(inwardNormal.Y, inwardNormal.X);
                        // Step 2: compute Rays on subsegments of the ray
                        SegmentedRayRep segmentedRay =
                            _rayCaster.ComputeSegmentedRayRep(origin, 1, layers, topLayerRegion, 40, 200, inwardDirection,0.05);

                        if (segmentedRay.ClosestMaxRankIntersection == 0)
                        {

                            var originmm=new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };
                            stabilityRegionValues[i] = new SegmentStability(originmm, new StabilityValues(0, 0, 0, 0, 0, true, false, false));
                        }
                        else
                        {
                            RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                            double deflection = analyser.ComputeDeflection(segmentedRay, settings);
                            if (double.IsNaN(deflection))
                            {
                                bool ho = true;
                            }
                            stabilityRegionValues[i] = ComputeStability(origin, deflection, segmentedRay.ClosestMaxRankIntersection,
                                segmentedRay.ClosestContourIntersection, segmentedRay.ClosestMaxRankIntersection);
                    }
                }//);
                stabilityValues.AddRange(stabilityRegionValues);
            }




            return new LayerStabilityAnalysisResult(stabilityValues.ToList());
        }

        private LayerStabilityAnalysisResult ComputeSegmentedSpiderCantileverStabilityForLayer(List<Paths64> layers, StabilityAnalysisSettings settings, int layerIndex)
        {

            var topLayerRegions = LayerRegion.CreateConnectionRegions(layers.Last());
            List<SegmentStability> stabilityValues = new List<SegmentStability>();

            int pointCount = 0;

            foreach (LayerRegion topLayerRegion in topLayerRegions)
            {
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

               Parallel.For(0, rays.Count, i =>
                //for (int i = 0; i < rays.Count; i++)

                {
                    int globalIndex = stabilityValues.Count + i;
                    if (layerIndex == 33 && (globalIndex == 127))
                    {
                        bool debugPoint = true;
                    }

                    // step 1 compute ofsetted analysis point.
                    var (origin, inwardNormal) = rays[i];
                    var analysisPoint = _rayCaster.CheckRankOfPointAndComputeOfsettedAnalysisPoint(origin, inwardNormal, layers, topLayerRegion, 0.3, 3, out bool fullyStablePoint, out bool structureTooThin);
                    if(fullyStablePoint)
                    {
                        stabilityRegionValues[i] = ComputeStability(analysisPoint, 0, 0, 0, 0);

                    }
                    else
                    {
                        // step 2 compute rays at analysis point. rays connected to mid will serve as local cantilevers
                        var rankedRaysAtTip = _rayCaster.ComputeRankedRaysInAllDirections(analysisPoint, layers, topLayerRegion, 200, 40, settings);
                        int maxRank = rankedRaysAtTip.StableRank;
                        var raysForCantilevers = rankedRaysAtTip.Rays.Where(r => r.MaxRank == maxRank);
                        //debug: use shortest mid Dist ray only
                        //double minDistMaxRank = raysForCantilevers.Min(r => r.ClosestMaxRankIntersection);
                        //var singleRay = raysForCantilevers.First(r => r.ClosestMaxRankIntersection < minDistMaxRank+0.001);

                        var selectedRaysAtTip = new RankedRayCastResult(raysForCantilevers.ToList(), analysisPoint, maxRank);//new RankedRayCastResult(new List<MidRayRep>() { singleRay }, analysisPoint, maxRank);//

                        var maxRankContour = layers[layers.Count - maxRank];
                        var contourOffset = Math.Sqrt(Clipper.DistanceSqr(analysisPoint,origin)) * Accuracy;
                        var factorizedRays = _rayCaster.FactorizeRankedRayCastResut(selectedRaysAtTip, topLayerRegion, maxRankContour, 40, 200, contourOffset);
                        RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                        double deflection = analyser.ComputeDeflection(factorizedRays, settings,0);
                        if (double.IsNaN(deflection))
                        {
                            bool fix = true;
                        }
                        stabilityRegionValues[i] = ComputeStability(origin, deflection, factorizedRays.Rays.Min(r => r.ClosestMaxRankIntersection), 0, 0);

                    }





                });
                stabilityValues.AddRange(stabilityRegionValues);
            }




            return new LayerStabilityAnalysisResult(stabilityValues.ToList());
        }
        





        private SegmentStability ComputeStability(Point64 origin,double deformation,double shortestDistanceToMid,double distanceToContour,double inwardDistanceToMid)
        {
            
            Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };

            StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0,deformation, inwardDistanceToMid,false,false,false);
            return new SegmentStability(center, stabilityValues);
        }


        private static void GetAnalysisPoints(Path64 path, int i, out List<(Point64,Point64)> originsAndNormals,double offset, double spacing)
        {
            if (Clipper.DistanceSqr(path[i], path[i+1]) < 3)
            {
                originsAndNormals = new List<(Point64,Point64)>();
                return;
            }

            double sdx  = path[i + 1].X - path[i].X;
            double sdy = path[i + 1].Y - path[i].Y;
            double segmentLength = Math.Sqrt(sdx * sdx + sdy * sdy);

            int rayCount = (int)Math.Round(segmentLength* Accuracy / spacing);

            originsAndNormals = new List<(Point64,Point64)>();
            Point64 normalDirection = new Point64(path[i].Y - path[i + 1].Y, path[i + 1].X - path[i].X);
            double dx = normalDirection.X;
            double dy = normalDirection.Y;
            double length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
            Point64 inwardNormal = Normalize(normalDirection);
            var step = new Point64(normalDirection, offset / length);

            for (int j = 0; j < rayCount; j++)
            {
                double s = (j+1.0) / (rayCount+1.0);
                Point64 origin = new Point64(path[i].X+s* sdx, path[i].Y+s*sdy);
                originsAndNormals.Add((origin+step, inwardNormal));
            }

            //final point is at end of segment (cornerpoint)

            if (i == 261)
            {
                bool test = true;
            }

            int indexNextSegmentEnd = (i + 2);
            if (indexNextSegmentEnd == path.Count)
                indexNextSegmentEnd = 1; //in our case the last and the first point of a path are identical.

            normalDirection = new Point64(path[i+1].Y - path[indexNextSegmentEnd].Y, path[indexNextSegmentEnd].X - path[i+1].X);
            normalDirection = Normalize(normalDirection);
            Point64 cornerNormal = Normalize(inwardNormal + normalDirection);
            originsAndNormals.Add((path[i+1], cornerNormal));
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
                    points.Add(new Point64((long)(point.X/Accuracy),(long)(point.Y/Accuracy)));
                }

                paths.Add(new Path64(points));
            }
            return new Paths64(paths);
        }

    }
}


public class StabilityAnalysisSettings
{
    public ProcessParameters ProcessParameters;
    public int MaxRank;
    public double MidDeformationScale;
    public bool OnlyUseMidConnectedRays;

    public StabilityAnalysisSettings(int maxRank, double midDeformationScale, ProcessParameters processParameters, bool onlyUseMidConnectedRays)
    {
        MaxRank = maxRank;
        MidDeformationScale = midDeformationScale;
        ProcessParameters = processParameters;
        OnlyUseMidConnectedRays = onlyUseMidConnectedRays;
    }
}

public class ProcessParameters
    {
        public double LayerThickness;
        public double MeltPoolDepth;
        public double totalShrinkage;

    }

    public class ContourRayCastMM
    {
        public ContourRayCastMM(Dictionary<int,double> rank2Distance, double distanceToContour, Point2D center, double angleFromInwardRad)
        {
            Rank2Distance = rank2Distance;
            DistanceToContour = distanceToContour;
            Center = center;
            this.angleFromInwardRad = angleFromInwardRad;

            int midRank = Rank2Distance.Keys.Max();
            int minRankNonZeroDistance = midRank;
            foreach (var d in Rank2Distance)
            {
                if (d.Value > 0)
                {
                    Math.Min(minRankNonZeroDistance, d.Key);
                }
            }
            Distance2Mid = Rank2Distance[midRank];
        }
        public Dictionary<int,double> Rank2Distance;
        public double DistanceToContour;
        public Point2D Center;
        public double angleFromInwardRad;
        public int RankOfOrigin;
        public double Distance2Mid;
    }


    public class CantileverRep
{
    public CantileverRep(double downfacingLengths, double thicknessTip, double thicknessAnchor, double angleFromMain, double midLengths, double thicknessMid, int stableRank)
    {
        DownfacingLengths = downfacingLengths;
        this.thicknessTip = thicknessTip;
        this.thicknessAnchor = thicknessAnchor;
        this.angleFromMain = angleFromMain;
        MidLengths = midLengths;
        this.thicknessMid = thicknessMid;
        StableRank = stableRank;
    }

    public double DownfacingLengths;
    public double MidLengths;
    public double thicknessTip;
    public double thicknessAnchor;
    public double thicknessMid;
    public double angleFromMain;
    public int StableRank;
}

public class RankedRayCastResult
{
    public List<MidRayRep> Rays;
    public Point64 rayCastOrigin;
    public int StableRank;

    public RankedRayCastResult(List<MidRayRep> rays, Point64 rayCastOrigin, int stableRank)
    {
        Rays = rays;
        this.rayCastOrigin = rayCastOrigin;
        StableRank = stableRank;
    }
}

public class FactorizedRankedRayCastResult
{
    public List<FactorizedMidRayRep> Rays;
    public Point64 rayCastOrigin;
    public int StableRank;
    public FactorizedRankedRayCastResult(List<FactorizedMidRayRep> rays, Point64 rayCastOrigin, int stableRank)
    {
        Rays = rays;
        this.rayCastOrigin = rayCastOrigin;
        StableRank = stableRank;
    }
}




public class SingleLayerRayCastResult
{
    public List<(double, double)> Orientation2ClosesContourIntersection;

    public SingleLayerRayCastResult(List<(double, double)> orientation2ClosesContourIntersection)
    {
        Orientation2ClosesContourIntersection = orientation2ClosesContourIntersection;
    }
}

public class LayerRegion
{
    public Paths64 ContourAndHoles;

    public static List<LayerRegion> CreateConnectionRegions(Paths64 layerPaths)
    {
        List<LayerRegion> regions = new List<LayerRegion>();
        foreach (var path in layerPaths)
        {
            if (Clipper.IsPositive(path))
            {
                regions.Add(new LayerRegion() { ContourAndHoles =  new Paths64() { path } });
            }
            else
            {
                //find the region this hole belongs to
                foreach (var region in regions)
                {
                    if (Clipper.PointInPolygon(path[0], region.ContourAndHoles[0]) != PointInPolygonResult.IsOutside)
                    {
                        region.ContourAndHoles.Add(path);
                        break;
                    }
                }
            }
        }
        return regions;
    }

}





