using Clipper2Lib;
using StabilityAnalysis;
using System;
using System.Collections.Generic;
using System.Collections.Specialized;
using System.ComponentModel.DataAnnotations;
using System.Diagnostics;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace StabilityAnalysis
{
    public class StabilityAnalyser
    {
        public static readonly double Accuracy = 0.001;
        public static readonly int MaxRank = 16;
        public static readonly double MaxDistanceForStability = 20;

        public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, ProcessParameters process)
        {

            List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l)).ToList();



            List<LayerStabilityAnalysisResult> stabilityResults = new List<LayerStabilityAnalysisResult>();
            for (int i = 0; i < layers.Count; i++)
            {
                int firstLyer = Math.Max(0, i - MaxRank);
                stabilityResults.Add(ComputeStabilityForLayer(ClipperLayers.GetRange(firstLyer, i - firstLyer + 1),process));
            }

            return stabilityResults;
        }

        private LayerStabilityAnalysisResult ComputeStabilityForLayer(List<Paths64> layers,ProcessParameters process)
        {
            var topLayerPaths = layers.Last();
            RayCaster rayCaster = new RayCaster(Accuracy);
            List<SegmentStability> stabilityValues = new List<SegmentStability>();
            foreach (var path in topLayerPaths) // go through all contours
            {
                for (int i = 0; i < path.Count; i++) //go through all segments of the contour
                {
                    //compute center of segment and inwards normal direction
                    var nexId = (i + 1) % path.Count;
                    if (GetAnalysisPoint(path, i, nexId, out var segmentCenter,  out var inwardNormal,0.3))
                    {
                        var ray = rayCaster.CreateRayCastAllDirections(segmentCenter, inwardNormal, layers, MaxRank,20,20);
                        CantileverCreator cantileverCreator = new CantileverCreator();
                        var cantilevers = ray.Select(r =>
                            cantileverCreator.CreateCantileverFromRay(r, process)).ToList();
                        RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                        double deformation = analyser.ComputeDeflection(cantilevers, process);

                        stabilityValues.Add(ComputeStability(segmentCenter, deformation, ray[0]));
                    }
                }
            }

            return new LayerStabilityAnalysisResult(stabilityValues);
        }

        private SegmentStability ComputeStability(Point64 origin,double deformation, ContourRayCastMM mainRay)
        {
            int originRank = mainRay.DistancesForRanks.FindIndex(d => d > 0) + 1;
            if (mainRay.DistancesForRanks.All(d => d == 0))
                originRank = MaxRank + 1;

            Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };

            StabilityValues stabilityValues = new StabilityValues(mainRay.DistancesForRanks.Last(), mainRay.DistanceToContour, originRank,deformation);
            return new SegmentStability(center, stabilityValues);
        }

        private SegmentStability ComputeStability(ContourRayCastMM ray)
        {
            int originRank = ray.DistancesForRanks.FindIndex(d => d >0)+1;
            if (ray.DistancesForRanks.All(d => d == 0))
                originRank = MaxRank + 1;


            StabilityValues stabilityValues = new StabilityValues(ray.DistancesForRanks.Last(),ray.DistanceToContour,originRank,0);
            return new SegmentStability(ray.Center, stabilityValues);
        }

        private static bool GetAnalysisPoint(Path64 path, int i, int nexId, out Point64 origin,out Point64 inwardNormal, double offset)
        {
            if (Clipper.DistanceSqr(path[i], path[nexId]) < 3)
            {
                origin = new Point64();
                inwardNormal = new Point64();
                return false;
            }

            Point64 segmentCenter = new Point64((path[i].X + path[nexId].X) / 2, (path[i].Y + path[nexId].Y) / 2);
            Point64 normalDirection = new Point64(path[i].Y - path[nexId].Y, path[nexId].X - path[i].X);

            double dx = normalDirection.X;
            double dy = normalDirection.Y;
            double length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
            inwardNormal = new Point64(normalDirection, 1.0 / length);
            var step = new Point64(normalDirection, offset / length);
            origin = segmentCenter+step;
            return true;
        }


        private static bool GetSegmentRay(Path64 path, int i, int nexId,out Point64 origin, out Point64 maxRayDirection)
        {
            if (Clipper.DistanceSqr(path[i], path[nexId])<3)
            {
                origin = new Point64();
                maxRayDirection = new Point64();
                return false;
            }
                
            Point64 segmentCenter = new Point64((path[i].X + path[nexId].X) / 2, (path[i].Y + path[nexId].Y) / 2);
            Point64 normalDirection = new Point64(path[i].Y- path[nexId].Y, path[nexId].X- path[i].X);

            

            double dx = normalDirection.X;
            double dy = normalDirection.Y;
            double length = Math.Sqrt(dx * dx + dy * dy)*Accuracy;
            maxRayDirection = new Point64(normalDirection,MaxDistanceForStability/length);
            origin = segmentCenter;
            return true;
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


    public class ProcessParameters
    {
        public double LayerThickness;
        public double MeltPoolDepth;
        public double totalShrinkage;

    }

    public class ContourRayCastMM
    {
        public ContourRayCastMM(List<double> distancesForRanks, double distanceToContour, Point2D center, double angleFromInwardRad)
        {
            DistancesForRanks = distancesForRanks;
            DistanceToContour = distanceToContour;
            Center = center;
            this.angleFromInwardRad = angleFromInwardRad;
        }
        public List<double> DistancesForRanks;
        public double DistanceToContour;
        public Point2D Center;
        public double angleFromInwardRad;
    }
}

public class CantileverRep
{
    public CantileverRep(double length, double thicknessTip, double thicknessAnchor, double angleFromMain)
    {
        Length = length;
        this.thicknessTip = thicknessTip;
        this.thicknessAnchor = thicknessAnchor;
        this.angleFromMain = angleFromMain;
    }

    public double Length;
    public double thicknessTip;
    public double thicknessAnchor;
    public double angleFromMain;
}

public class CantileverCreator
{
    public CantileverRep CreateCantileverFromRay(ContourRayCastMM ray, ProcessParameters process)
    {
        double distanceMid = Math.Max(0.2,ray.DistancesForRanks.Last());

        double totalToMidDistanceRatio = ray.DistanceToContour/distanceMid;
        double lengthIncrease = Math.Min(2, totalToMidDistanceRatio);

        double cantileverTotalLength = distanceMid*lengthIncrease;
        int rank = ray.DistancesForRanks.FindIndex(d => d > 0);
        double thicknessTip = process.LayerThickness* rank+ process.MeltPoolDepth;
        double thicknessAnchor = process.LayerThickness * ray.DistancesForRanks.Count + process.MeltPoolDepth;

        return new CantileverRep(cantileverTotalLength, thicknessTip, thicknessAnchor, ray.angleFromInwardRad);
    }
}

