using Clipper2Lib;

namespace StabilityAnalysis;

public class SimplifiedRayCaster
{
    private readonly double Clipper2MMSCale;

    public SimplifiedRayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
    }

    public RayCastResult ComputeRaysInAllDirections(Point64 origin, Point64 inwardNormal, List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
         double maxRayLengths, int rayCount, StabilityAnalysisSettings settings, double contourOffset, int maxUnstableRank)
    {
        //Step 0: Find point inside contour
        bool pointOutside = true;
        int reductionCount = 0;
        Point64 testPoint;
        var TopLayer = PaddedLayerBucket.Last();

        //Step 1: check whether this particular point has rank <= maxRankForAnalysis
        var stableLayer = PaddedLayerBucket[PaddedLayerBucket.Count - 1 - maxUnstableRank];
        testPoint = origin + new Point64(inwardNormal, 0.01);
        bool OriginNeedsAnalysis = IsPointOutsideContour(testPoint, stableLayer);
        if (!OriginNeedsAnalysis)
        {
            return new RayCastResult(new List<RayRep>(), true, false, 0, 0, 0, origin, 0);
        }
        
        do
        {
            testPoint = origin + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, TopLayer);
            contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside&&reductionCount<5);

        if (pointOutside)
            return new RayCastResult(new List<RayRep>(), false, true, 0, 0,0, origin,0);
        origin = testPoint; 

        

        
        
        //Step 2: compute ray casts for all directions
        List<RayRep> rays = new List<RayRep>();
        double angleStep = Math.PI * 2 / rayCount;
        for (int i = 0; i < rayCount; i++)
        {
            var rayDirection = RotateNormal(inwardNormal, i * angleStep);
            var rayVector = new Point64(rayDirection, maxRayLengths);
            var RayEnd = new Point64(origin.X + rayVector.X, origin.Y + rayVector.Y);

            //Step 3: compute the lenths of the ray inside the top layer
            Clipper64 clipper = new Clipper64();
            Paths64 closedSolution = new Paths64();
            Paths64 rayInsideTopLayer = new Paths64();

            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, RayEnd }));
            clipper.AddClip(layerRegion.ContourAndHoles);
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideTopLayer);
            GetConnectedPath(rayInsideTopLayer, origin, out var connectedRayEnd);
            double firstContourIntersection = Math.Sqrt(Clipper.DistanceSqr(origin, connectedRayEnd)) * Clipper2MMSCale;
            double lastContourIntersection = GetfarthestPoint(rayInsideTopLayer, origin) * Clipper2MMSCale;



            //Step 4: compute intersection with the highest rank layer
            bool foundAnyMid = false;
            bool foundConnectedMid = false;
            int stableIndex = -1;
            double closestMidIntersection = double.MaxValue;
            while (!foundAnyMid&&stableIndex<PaddedLayerBucket.Count-1)
            {
                stableIndex++;
                stableLayer = PaddedLayerBucket[stableIndex];
                clipper = new Clipper64();
                clipper.AddOpenSubject(rayInsideTopLayer);
                clipper.AddClip(stableLayer);
                Paths64 rayInsideMid = new Paths64();
                clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideMid);
                foundAnyMid = GetClosestPath(rayInsideMid, origin, out var stablePoint);


                if (foundAnyMid)
                {
                    //Check distance and compare to firstContourIntersection
                    closestMidIntersection = Math.Sqrt(Clipper.DistanceSqr(origin, stablePoint)) * Clipper2MMSCale;
                    foundConnectedMid = closestMidIntersection < firstContourIntersection;
                }
            }


            int stableRank = PaddedLayerBucket.Count - stableIndex;

            if (foundConnectedMid) // Todo: handle case where no mid is reached anywhere...
            {
                rays.Add(new RayRep(lastContourIntersection, AngleFromDirection(rayDirection), firstContourIntersection,
                    stableRank, closestMidIntersection, true));
            }
            else if (foundAnyMid)
            {
                //In in this case no higher rank than the origin was reached.
                rays.Add(new RayRep(lastContourIntersection, AngleFromDirection(rayDirection), firstContourIntersection,
                    stableRank, closestMidIntersection, false));
            }
        }

        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        int maxRank = rays.Max(c => c.MaxRank);
        double firstMidDistance = rays[0].ClosestMaxRankIntersection;
        double inwardDistanceContour = rays[0].ClosestContourIntersection;
        double shortestMidDistance = rays.Where(r => r.MaxRank == maxRank).Min(r => r.ClosestMaxRankIntersection);
        return new RayCastResult(rays, false, false, inwardDistanceContour, firstMidDistance,shortestMidDistance, origin, maxRank);
    }

    // compute the rotation angle from direction (1,0) of a given direction vector
    private double AngleFromDirection(Point64 direction)
    {
        return Math.Atan2(direction.Y, direction.X); 
    }



    private double GetfarthestPoint(Paths64 pathes, Point64 origin)
    {
        double maxDistance = 0;
        foreach (var path in pathes)
        {
            double distance = Math.Sqrt(Math.Max(Clipper.DistanceSqr(path[0], origin), Clipper.DistanceSqr(path[1], origin)));
            if (distance > maxDistance)
            {
                maxDistance = distance;
            }
        }
        return maxDistance;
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
                return false;
            }

            if (pip == PointInPolygonResult.IsInside)
                insideCount++;
        }

        // EvenOdd: odd = inside filled region, even = outside
        return (insideCount % 2) == 0;
    }


}