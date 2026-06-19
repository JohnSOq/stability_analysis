using Clipper2Lib;
using System;
using System.Collections.Generic;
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

        public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers)
        {

            List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l)).ToList();



            List<LayerStabilityAnalysisResult> stabilityResults = new List<LayerStabilityAnalysisResult>();
            for (int i = 0; i < layers.Count; i++)
            {
                int firstLyer = Math.Max(0, i - MaxRank);
                stabilityResults.Add(ComputeStabilityForLayer(ClipperLayers.GetRange(firstLyer, i - firstLyer + 1)));
            }

            return stabilityResults;
        }

        private LayerStabilityAnalysisResult ComputeStabilityForLayer(List<Paths64> layers)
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
                    if (GetSegmentRay(path, i, nexId, out var segmentCenter, out var maxRayDirection))
                    {
                        var ray = rayCaster.CreateContourRayCast(segmentCenter, maxRayDirection, layers, MaxRank);
                        stabilityValues.Add(ComputeStability(ray));
                    }
                }
            }

            return new LayerStabilityAnalysisResult(stabilityValues);
        }


        private SegmentStability ComputeStability(ContourRayCastMM ray)
        {
            int originRank = ray.DistancesForRanks.FindIndex(d => d >0)+1;
            if (ray.DistancesForRanks.All(d => d == 0))
                originRank = MaxRank + 1;


            StabilityValues stabilityValues = new StabilityValues(ray.DistancesForRanks.Last(),ray.DistanceToContour,originRank);
            return new SegmentStability(ray.Center, stabilityValues);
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


    

    public class ContourRayCastMM
    {
        public ContourRayCastMM(List<double> distancesForRanks, double distanceToContour, Point2D center)
        {
            DistancesForRanks = distancesForRanks;
            DistanceToContour = distanceToContour;
            Center = center;
        }
        public List<double> DistancesForRanks;
        public double DistanceToContour;
        public Point2D Center;
    }


}
