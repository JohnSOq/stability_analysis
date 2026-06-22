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



            LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
            Parallel.For(0, layers.Count, i =>
            {
                int firstLyer = Math.Max(0, i - MaxRank);
                stabilityResults[i]=(ComputeStabilityForLayer(ClipperLayers.GetRange(firstLyer, i - firstLyer + 1),
                    process));
                Console.WriteLine(stabilityResults.Where(r=>r!=null).Count());
            });

            return stabilityResults.ToList();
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

                    GetAnalysisPoint(path, i, nexId, out var segmentCenter, out var inwardNormal, 0.3,1);
                    foreach (var origin in segmentCenter)
                    {
                        if (origin.X > 100/Accuracy)
                        {
                            bool thisOne=true;
                        }
                        var rays = rayCaster.CreateRayCastAllDirections(origin, inwardNormal, layers, MaxRank,20,20);
                        CantileverCreator cantileverCreator = new CantileverCreator();
                        var cantilevers = cantileverCreator.CreateMidConnectedCantilevers(rays, process);
                        RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                        double deformation = analyser.ComputeDeflection(cantilevers, process);

                        stabilityValues.Add(ComputeStability(origin, deformation, rays));
                    }
                }
            }

            return new LayerStabilityAnalysisResult(stabilityValues);
        }

        private SegmentStability ComputeStability(Point64 origin,double deformation, List<ContourRayCastMM> rays)
        {
            var mainRay = rays[0];
            int originRank = mainRay.DistancesForRanks.FindIndex(d => d > 0) + 1;
            if (mainRay.DistancesForRanks.All(d => d == 0))
                originRank = MaxRank + 1;

            double shortestAnchorDistance = rays.Min(r => r.DistancesForRanks.Last());

            if (shortestAnchorDistance > mainRay.DistancesForRanks.Last())
            {
                bool howhow = true;
            }

            double inwardDistanceToAnchor = mainRay.DistancesForRanks.Last();

            Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };



            StabilityValues stabilityValues = new StabilityValues(shortestAnchorDistance, mainRay.DistanceToContour, originRank,deformation,mainRay.DistancesForRanks.Last());
            return new SegmentStability(center, stabilityValues);
        }
        
        private static void GetAnalysisPoint(Path64 path, int i, int nexId, out List<Point64> origins,out Point64 inwardNormal, double offset, double spacing)
        {
            if (Clipper.DistanceSqr(path[i], path[nexId]) < 3)
            {
                origins = new List<Point64>();
                inwardNormal = new Point64();
                return;
            }

            double sdx  = path[nexId].X - path[i].X;
            double sdy = path[nexId].Y - path[i].Y;
            double segmentLength = Math.Sqrt(sdx * sdx + sdy * sdy);

            int rayCount = (int)Math.Max(1,Math.Round(segmentLength* Accuracy / spacing));

            double segmentStep = segmentLength / rayCount;
            origins = new List<Point64>();
            Point64 normalDirection = new Point64(path[i].Y - path[nexId].Y, path[nexId].X - path[i].X);
            double dx = normalDirection.X;
            double dy = normalDirection.Y;
            double length = Math.Sqrt(dx * dx + dy * dy) * Accuracy;
            inwardNormal = new Point64(normalDirection, 1.0 / length);
            var step = new Point64(normalDirection, offset / length);

            for (int j = 0; j < rayCount; j++)
            {
                double s = (j+1.0) / (rayCount+1.0);
                Point64 origin = new Point64(path[i].X+s* sdx, path[i].Y+s*sdy);
                origins.Add(origin+step);
            }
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
    public CantileverRep(double downfacingLengths, double thicknessTip, double thicknessAnchor, double angleFromMain, double midLengths, double thicknessMid)
    {
        DownfacingLengths = downfacingLengths;
        this.thicknessTip = thicknessTip;
        this.thicknessAnchor = thicknessAnchor;
        this.angleFromMain = angleFromMain;
        MidLengths = midLengths;
        this.thicknessMid = thicknessMid;
        if (midLengths < 0)
        {
            bool wait = true;
        }
    }

    public double DownfacingLengths;
    public double MidLengths;
    public double thicknessTip;
    public double thicknessAnchor;
    public double thicknessMid;
    public double angleFromMain;
}

public class CantileverCreator
{
    public CantileverRep CreateCantileverFromRay(ContourRayCastMM ray, ProcessParameters process)
    {
        double distanceMid = Math.Max(0.2,ray.DistancesForRanks.Last());
        double nonDownfaceLengths = 0.5 * (ray.DistanceToContour - distanceMid);

        int rank = ray.DistancesForRanks.FindIndex(d => d > 0);
        double thicknessTip = process.LayerThickness* (rank-1)+ process.MeltPoolDepth;
        double thicknessAnchor = process.LayerThickness * (ray.DistancesForRanks.Count-1) + process.MeltPoolDepth;

        return new CantileverRep(distanceMid, thicknessTip, thicknessAnchor, ray.angleFromInwardRad,nonDownfaceLengths,thicknessAnchor*2);
    }

    public List<CantileverRep> CreateMidConnectedCantilevers(List<ContourRayCastMM> rays, ProcessParameters process)
    {
        List<CantileverRep> cantilevers = new List<CantileverRep>();
        foreach (var ray in rays)
        {
            if (ray.DistancesForRanks.Last() < 1000)
            {
                cantilevers.Add(CreateCantileverFromRay(ray,process));
            }
        }
        return cantilevers;
    }
}

