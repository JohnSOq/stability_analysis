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
        public static readonly int MaxRankDownFace = 16; //we will look at MaxRankDownFace+1 layers. the very first layer is the contour of the mid region...
        public static readonly double MaxDistanceForStability = 20;
        public static readonly int maxRankForAnalysis = 3;

        public List<LayerStabilityAnalysisResult> ComputeStability(IReadOnlyList<PolylineLayer> layers, ProcessParameters process)
        {

            List<Paths64> ClipperLayers = layers.Select(l => CreateClipperPaths(l)).ToList();


            LayerIntersectionTracker intersectionTracker = new LayerIntersectionTracker(MaxRankDownFace);

            LayerStabilityAnalysisResult[] stabilityResults = new LayerStabilityAnalysisResult[layers.Count];
            stabilityResults[0] = new LayerStabilityAnalysisResult(new List<SegmentStability>()); //first layer is always stable
            intersectionTracker.UpdateBucket(ClipperLayers[0]);
            //Parallel.For(0, layers.Count, i =>
            for (int i = 1; i < layers.Count; i++)
            {
                intersectionTracker.UpdateBucket(ClipperLayers[i]);
                stabilityResults[i]=(ComputeStabilityForLayer(intersectionTracker.GetTopLayer(), intersectionTracker.GetOuterRankContour(4), intersectionTracker.GetMidLayer(),
                    process, i));
                Console.WriteLine(stabilityResults.Where(r=>r!=null).Count());
            }//);

            return stabilityResults.ToList();
        }

        private LayerStabilityAnalysisResult ComputeStabilityForLayer(Paths64 topLayer,Paths64 stableLayer, Paths64 midLayer ,ProcessParameters process, int layerIndex)
        {
            if (layerIndex == 178)
            {
                bool thisone = true;
            }
            
            SimplifiedRayCaster rayCaster = new SimplifiedRayCaster(Accuracy);
            List<(Point64 rayCenter, Point64 rayDirection)> rays =
                new List<(Point64 rayCenter, Point64 rayDirection)>();
            foreach (var topPath in topLayer) // go through all contours
            {
                
                for (int i = 0; i < topPath.Count-1; i++) //go through all segments of the contour
                {
                    //compute center of segment and inwards normal direction

                    GetAnalysisPoints(topPath, i, out var segmentCenters,  0, 1);
                    rays.AddRange(segmentCenters);
                }

            }

            SegmentStability[] stabilityValues = new SegmentStability[rays.Count];

            //Parallel.For(0,rays.Count, i =>
            for (int i = 0; i < rays.Count; i++)
            
            {
                if (layerIndex == 178 && (i == 261))
                {
                    bool thisone = true;
                }

                var (origin, inwardNormal) = rays[i];
                var RayCastResult = rayCaster.ComputeAnchoredDownfaceCantilevers(origin, inwardNormal, topLayer, midLayer, stableLayer, MaxRankDownFace, 20, 20, MaxRankDownFace+1, process,0.2);
                
                if (RayCastResult.FullyStablePoint || RayCastResult.TooThin)
                {
                    stabilityValues[i] = new SegmentStability(
                        new Point2D(origin.X * Accuracy, origin.Y * Accuracy),
                        new StabilityValues(0, 0, 0, 0, 0,RayCastResult.FullyStablePoint, RayCastResult.TooThin));
                }
                else
                {
                    RayCantileverAnalyser analyser = new RayCantileverAnalyser();
                    double deformation = analyser.ComputeDeflection(RayCastResult.Cantilevers, process);
                    stabilityValues[i] = ComputeStability(origin, deformation, RayCastResult.shortestDistanceMid, RayCastResult.inwardDistanceContour, RayCastResult.inwardDistanceMid);
                }
            }//);
            return new LayerStabilityAnalysisResult(stabilityValues.ToList());
        }

        private SegmentStability ComputeStability(Point64 origin,double deformation,double shortestDistanceToMid,double distanceToContour,double inwardDistanceToMid)
        {
            
            Point2D center = new Point2D() { X = origin.X * Accuracy, Y = origin.Y * Accuracy };

            StabilityValues stabilityValues = new StabilityValues(shortestDistanceToMid, distanceToContour, 0,deformation, inwardDistanceToMid,false,false);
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

            int indexNextSegmentEnd = (i + 2) % path.Count;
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
    public CantileverRep(double downfacingLengths, double thicknessTip, double thicknessAnchor, double angleFromMain, double midLengths, double thicknessMid)
    {
        DownfacingLengths = downfacingLengths;
        this.thicknessTip = thicknessTip;
        this.thicknessAnchor = thicknessAnchor;
        this.angleFromMain = angleFromMain;
        MidLengths = midLengths;
        this.thicknessMid = thicknessMid;
        if (midLengths <= 0)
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

public class RayCastAnalysisResult
{
    public List<CantileverRep> Cantilevers;
    public  bool FullyStablePoint;
    public  bool TooThin;
    public double inwardDistanceContour;
    public double inwardDistanceMid;
    public double shortestDistanceMid;
    public Point64 rayCastOrigin;

    public RayCastAnalysisResult(List<CantileverRep> cantilevers, bool fullyStablePoint, bool tooThin, double inwardDistanceContour, double inwardDistanceMid, double shortestDistanceMid, Point64 rayCastOrigin)
    {
        Cantilevers = cantilevers;
        FullyStablePoint = fullyStablePoint;
        TooThin = tooThin;
        this.inwardDistanceContour = inwardDistanceContour;
        this.inwardDistanceMid = inwardDistanceMid;
        this.shortestDistanceMid = shortestDistanceMid;
        this.rayCastOrigin = rayCastOrigin;
    }
}

public class CantileverCreator
{
    public CantileverRep CreateCantileverFromRay(ContourRayCastMM ray, ProcessParameters process)
    {
        double distanceMid = Math.Max(0.1,ray.Distance2Mid);
        double nonDownfaceLengths = Math.Max(0.1,ray.DistanceToContour - distanceMid);

        int rank = ray.RankOfOrigin;
        double thicknessTip = process.LayerThickness* (rank-1)+ process.MeltPoolDepth;
        double thicknessAnchor = process.LayerThickness * (ray.Rank2Distance.Count-1) + process.MeltPoolDepth;

        return new CantileverRep(distanceMid, thicknessTip, thicknessAnchor, ray.angleFromInwardRad,nonDownfaceLengths,thicknessAnchor*2);
    }

    public List<CantileverRep> CreateMidConnectedCantilevers(List<ContourRayCastMM> rays, ProcessParameters process)
    {
        List<CantileverRep> cantilevers = new List<CantileverRep>();
        foreach (var ray in rays)
        {
            if (ray.Distance2Mid < 1000)
            {
                cantilevers.Add(CreateCantileverFromRay(ray,process));
            }
        }
        return cantilevers;
    }
}

