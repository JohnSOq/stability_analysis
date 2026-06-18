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

        List<LayerStabilityAnalysisResult> ComputeStability(List<PolylineLayer> layers)
        {
            Dictionary<int, Paths64> Rank2Contour = InitiateRankContours(layers, 0);
            List<LayerStabilityAnalysisResult> stabilityResults = new List<LayerStabilityAnalysisResult>();
            //layer 0 is nonsensical for stability analysis, so we start with layer 1
            stabilityResults.Add(new LayerStabilityAnalysisResult(new List<PolylineStabilityAnalysisResult>()));

            for (int i = 1; i < layers.Count; i++)
            {
                UpdateRanks(ref Rank2Contour, layers[i - 1], layers[i]);
                
            }





            return null;
        }

        private LayerStabilityAnalysisResult ComputeStabilityForLayer(PolylineLayer topLayer,
            Dictionary<int, Paths64> Rank2Contour)
        {
            var topLayerPaths = CreateClipperPaths(topLayer);

            foreach (var path in topLayerPaths)
            {
                for (int i = 0; i < path.Count; i++)
                {
                    var nexId = (i + 1) % path.Count;
                    Point64 segmentCenter = new Point64((path[i].X + path[nexId].X) / 2, (path[i].Y + path[nexId].Y) / 2);
                    Point64 normalDirection = new Point64(path[i].Y- path[nexId].Y, path[nexId].X- path[i].X);
                    double dx = normalDirection.X;
                    double dy = normalDirection.Y;
                    double length = Math.Sqrt(dx * dx + dy * dy)*Accuracy;
                    Point64 maxRayDirection = new Point64(normalDirection,MaxDistanceForStability/length);


                }
            }
        }




        private void UpdateRanks(ref Dictionary<int, Paths64> rankContours,PolylineLayer newRank1Layer,
            PolylineLayer newTopLayer)
        {

            var topLayer = CreateClipperPaths(newTopLayer);

            for (int i = MaxRank; i > 1; i--)
            {
                //intersect rank i contour with new top layer and set rank to i+1

                var newRankContour = rankContours[i - 1];
                rankContours[i] = Clipper.Intersect(newRankContour, topLayer, FillRule.NonZero);
            }
            rankContours[1] = Clipper.Intersect(CreateClipperPaths(newRank1Layer), topLayer, FillRule.NonZero);
        
            
        }

        private Dictionary<int, Paths64> InitiateRankContours(List<PolylineLayer> layers, int topLayerIndex)
        {
            Dictionary<int, Paths64> Rank2Contour = new Dictionary<int, Paths64>();
            Paths64 currentRankLayer = CreateClipperPaths(layers[topLayerIndex]);
            for (int i = 1; i <= MaxRank; i++)
            {
                if (topLayerIndex-i<0)
                {
                    Rank2Contour[i] = currentRankLayer;
                }
                else
                {
                    var layerForRank = CreateClipperPaths(layers[topLayerIndex - i]);
                    var intersectionResult = Clipper.Intersect(layerForRank, currentRankLayer, FillRule.NonZero);
                    Rank2Contour[i]= intersectionResult;
                    currentRankLayer = intersectionResult;
                }
            }

            return Rank2Contour;
        }

        private Paths64 CreateClipperPaths(PolylineLayer layer)
        {
            List<Path64> paths = new List<Path64>();
            foreach (var layerPolyline in layer.Polylines)
            {
                List<Point64> points = new List<Point64>();
                foreach (var point in layerPolyline.Points)
                {
                    points.Add(new Point64((long)point.X/Accuracy,(long)point.Y/Accuracy));
                }

                paths.Add(new Path64(points));
            }
            return new Paths64(paths);
        }

    }



    public class RayCaster
    {
        public ContourRayCast CreateContourRayCast(Point64 origin, Point64 maxRayDirection, Paths64 topLayer, List<Paths64> previousLayers)
        {
            var originalRay = new Path64(new List<Point64>()
                { origin, new Point64(origin.X + maxRayDirection.X, origin.Y + maxRayDirection.Y) });
            //check where the ray exits C0

            Clipper64 clipper = new Clipper64();

            clipper.AddOpenSubject(originalRay);
            clipper.AddClip(topLayer);
            Paths64 closedSolution= new Paths64();
            Paths64 openSolution=new Paths64();
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
            var currentRay = GetPathClosestToOrigin(openSolution, origin);
            double distance2Contour = Clipper.DistanceSqr(currentRay[1], origin);
            // go through previous layers (last to first) and compute intersection. the point closes to the origin is the point where the ray would reach higher rank
            List<double> RankDistances = new List<double>();
            for (int i = previousLayers.Count-1; i >= 0; i++)
            {
                clipper = new Clipper64();
                clipper.AddOpenSubject(currentRay);
                clipper.AddClip(previousLayers[i]);
                clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
                currentRay = GetPathClosestToOrigin(openSolution, origin);
                int rank = previousLayers.Count - i;
                RankDistances.Add(Clipper.DistanceSqr(currentRay[0], origin));
            }
            RankDistances.Add(distance2Contour);


            return new ContourRayCast(RankDistances);
        }

        Path64 GetPathClosestToOrigin(Paths64 pathes, Point64 origin)
        {
            if (pathes.Count == 1)
            {
                return pathes[0];
            }
            double minDistance = double.MaxValue;
            Path64 closestPath = null;
            foreach (var path in pathes)
            {
                foreach (var point in path)
                {
                    double distance = Clipper.DistanceSqr(point, origin);
                    if (distance < minDistance)
                    {
                        minDistance = distance;
                        closestPath = path;
                    }
                }
            }
            return closestPath;
        }



        public List<double> Clip(Point64 origin, Point64 direction, Paths64 contour)
        {

        }
    }

    public class LayerStabilityAnalysisResult
    {
        public LayerStabilityAnalysisResult(List<PolylineStabilityAnalysisResult> polyLineStabilies)
        {
            PolyLineStabilies = polyLineStabilies;
        }
        public List<PolylineStabilityAnalysisResult> PolyLineStabilies { get; }

    }

    public class PolylineStabilityAnalysisResult
    {
        public Polyline2D Polyline { get; }
        public List<StabilityValues> ValuesForSegments { get; }


    }

    public class StabilityValues
    {
        public double DistanceToAnchor { get; }
    }

    public class ContourRayCast
    {
        public ContourRayCast(List<double> distancesForRanks)
        {
            DistancesForRanks = distancesForRanks;
        }
        public List<double> DistancesForRanks;
    }


}
