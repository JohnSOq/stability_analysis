using Clipper2Lib;

namespace StabilityAnalysis;

public class SimplifiedRayCaster
{
    private readonly double Clipper2MMSCale;

    public SimplifiedRayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
    }

    public RayCastAnalysisResult ComputeAnchoredDownfaceCantilevers(Point64 origin, Point64 inwardNormal,Paths64 TopLayer, Paths64 MidLayer, Paths64 FullyStableContour,
        int maxDownFaceRank, double maxRayLengths, int rayCount, int midRank, ProcessParameters process, double contourOffset)
    {
        //Step 0: Find point inside contour
        bool pointOutside = true;
        int reductionCount = 0;
        Point64 testPoint;
        do
        {
            testPoint = origin + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, TopLayer);
            contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside&&reductionCount<5);

        if (pointOutside)
            return new RayCastAnalysisResult(new List<CantileverRep>(), false, true, 0, 0,0, origin);
        
        origin = testPoint; 
        //Step 1: check whether this particular point has rank <= maxRankForAnalysis
        bool OriginNeedsAnalysis = IsPointOutsideContour(origin, MidLayer);

        if(!OriginNeedsAnalysis)
        {
            return new RayCastAnalysisResult(new List<CantileverRep>(), true, false, 0, 0,0, origin);
        }



        //Step 2: compute ray casts for all directions
        List<CantileverRep> cantilevers = new List<CantileverRep>();
        double angleStep = Math.PI * 2 / rayCount;
        double firstCnotourDistance = 0;
        double firstMidDistance = 0;
        double shortestMidDistance = double.MaxValue;
        for (int i = 0; i < rayCount; i++)
        {
            var rayDirection = RotateNormal(inwardNormal, i * angleStep);
            var rayVector = new Point64(rayDirection, maxRayLengths);
            var RayEnd = new Point64(origin.X+rayVector.X, origin.Y+rayVector.Y);

            //Step 3: compute the lenths of the ray inside the top layer
            Clipper64 clipper = new Clipper64();
            Paths64 closedSolution = new Paths64();
            Paths64 openSolution = new Paths64();

            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, RayEnd }));
            clipper.AddClip(TopLayer);
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
            bool rayInContourExists=GetConnectedPath(openSolution, origin, out var connectedRayEnd);
            double distance2Contour = Math.Sqrt(Clipper.DistanceSqr(origin, connectedRayEnd)) * Clipper2MMSCale;


            clipper = new Clipper64();
            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, connectedRayEnd }));
            clipper.AddClip(MidLayer);
            
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
            bool midConnection = GetClosestPath(openSolution, origin, out var midPoint);
            double distance2Mid = double.MaxValue;
            if (midConnection) // Todo: handle case where no mid is reached anywhere...
            {
                distance2Mid = Math.Sqrt(Clipper.DistanceSqr(origin, midPoint)) * Clipper2MMSCale;
                double midSectionLength = distance2Contour - distance2Mid;

                var thicknessAtAnchorPoint = midRank * process.LayerThickness + process.MeltPoolDepth;
                //add contour offset
                distance2Mid += contourOffset;
                distance2Contour += contourOffset;

                cantilevers.Add(new CantileverRep(distance2Mid, process.MeltPoolDepth, thicknessAtAnchorPoint,
                    i * angleStep, midSectionLength, 2 * thicknessAtAnchorPoint));
                shortestMidDistance = Math.Min(shortestMidDistance, distance2Mid);
            }

            if (distance2Mid < 0.0001)
            {
                bool how = true;
            }


            if (i == 0)
            {
                firstCnotourDistance = distance2Contour;
                firstMidDistance = distance2Mid;
            }
        }

        return new RayCastAnalysisResult(cantilevers, false, false, firstCnotourDistance, firstMidDistance,shortestMidDistance, origin);
    }

    bool GetConnectedPath(Paths64 pathes, Point64 origin, out Point64 endPoint)
    {
        double equalityThresholdSquared = 2;

        if (!pathes.Any()) //no solution, therfore distance =0
        {
            endPoint = origin;
            return false;
        }
        else
        {//find the path which is connected to origin.
            foreach (var path in pathes)
            {
                double distance = Clipper.DistanceSqr(path[0], origin);
                if (distance < equalityThresholdSquared)
                {
                    endPoint = path[1];
                    return true;
                }
            }

            endPoint = origin;
            return false;
        }
    }

    bool GetClosestPath(Paths64 paths, Point64 origin, out Point64 startPoint)
    {
        startPoint = new Point64();
        if (!paths.Any())
        {
            return false;
        } else if (paths.Count == 1)
        {
            startPoint = paths[0][0];
            return true;
        }
        else
        {
            double minDistance = double.MaxValue;

                foreach (var path in paths)
                {
                    double distance = Clipper.DistanceSqr(path[0], origin);
                    if (distance < minDistance)
                    {
                        minDistance = distance;
                        startPoint = path[0];
                    }
                }

                return true;
        }
    }

    private Point64 RotateNormal(Point64 originalDirection, double angleRad)
    {
        double cosa = Math.Cos(angleRad);
        double sina = Math.Sin(angleRad);
        return new Point64(originalDirection.X * cosa - originalDirection.Y * sina, originalDirection.Y * cosa + originalDirection.X * sina);
    }

    private bool IsPointOutsideContour(Point64 point, Paths64 paths)
    {
        int insideCount = 0;

        foreach (var path in paths)
        {
            if (path == null || path.Count < 3) continue;

            var pip = Clipper.PointInPolygon(point, path);

            if (pip == PointInPolygonResult.IsOn)
            {
                // boundary policy: point is not outside
                return true;
            }

            if (pip == PointInPolygonResult.IsInside)
                insideCount++;
        }

        // EvenOdd: odd = inside filled region, even = outside
        return (insideCount % 2) == 0;
    }


}