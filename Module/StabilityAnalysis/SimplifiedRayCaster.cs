using Clipper2Lib;

namespace StabilityAnalysis;

public class SimplifiedRayCaster
{
    private readonly double Clipper2MMSCale;
    private readonly double MM2ClipperScale;

    public SimplifiedRayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
        MM2ClipperScale = 1.0/clipper2MmsCale;
    }

    public RankedRayCastResult ComputeRankedRaysInAllDirections(Point64 contourPoint, Point64 inwardNormal, List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
         double maxRayLengths, int rayCount, StabilityAnalysisSettings settings, double contourOffset, int maxUnstableRank)
    {
        //Step 0: Find point inside contour
        bool pointOutside = true;
        int reductionCount = 0;
        Point64 testPoint;
        var TopLayer = PaddedLayerBucket.Last();

        //Step 1: check whether this particular point has rank <= maxRankForAnalysis
        var stableLayer = PaddedLayerBucket[PaddedLayerBucket.Count - 1 - maxUnstableRank];
        testPoint = contourPoint + new Point64(inwardNormal, 0.01);
        bool OriginNeedsAnalysis = IsPointOutsideContour(testPoint, stableLayer);
        if (!OriginNeedsAnalysis)
        {
            return new RankedRayCastResult(new List<RayRep>(), true, false, 0, 0, 0, contourPoint, 0,false);
        }
        
        do
        {
            testPoint = contourPoint + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, TopLayer);
            contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside&&reductionCount<5);

        if (pointOutside)
            return new RankedRayCastResult(new List<RayRep>(), false, true, 0, 0,0, contourPoint,0,false);
        contourPoint = testPoint; 

        

        
        
        //Step 2: compute ray casts for all directions
        List<RayRep> rays = new List<RayRep>();
        double angleStep = Math.PI * 2 / rayCount;
        for (int i = 0; i < rayCount; i++)
        {
            var ray =ComputeRay(contourPoint,  PaddedLayerBucket, layerRegion, maxRayLengths, i * angleStep);
            if(ray!=null)
                rays.Add(ray);
        }

        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        int maxRank = rays.Max(c => c.MaxRank);
        double firstMidDistance = rays[0].ClosestMaxRankIntersection;
        double inwardDistanceContour = rays[0].ClosestContourIntersection;
        double shortestMidDistance = rays.Where(r => r.MaxRank == maxRank).Min(r => r.ClosestMaxRankIntersection);

        if (rays.Count == 0)
        {
            return new RankedRayCastResult(
                rays, false, false,
                0, 0, 0,
                contourPoint,
                1,
                unsupported: true);
        }

        return new RankedRayCastResult(rays, false, false, inwardDistanceContour, firstMidDistance,shortestMidDistance, contourPoint, maxRank,false);
    }

    public RayRep ComputeRay(Point64 origin,  List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
        double maxRayLengths, double angle)
    {
        Paths64 stableLayer;
        var rayDirection = RotateNormal(new Point64(MM2ClipperScale,0), angle);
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

        RayRep raypRep = null;
        if (foundConnectedMid || foundAnyMid)
        {
            if (foundConnectedMid) // Todo: handle case where no mid is reached anywhere...
            {
                raypRep = new RayRep(lastContourIntersection, angle,
                    firstContourIntersection,
                    stableRank, closestMidIntersection, true);
            }
            else
            {
                //In in this case no higher rank than the origin was reached.
                raypRep = new RayRep(lastContourIntersection,angle,
                    firstContourIntersection,
                    stableRank, closestMidIntersection, false);
            }
        }

        return raypRep;
    }


    public SingleLayerRayCastResult ComputSingleLayerRayCastInAllDirections(Point64 origin, LayerRegion layerRegion,
        int rayCount, double maxRayLength)
    {
        double angleStep = Math.PI * 2 / rayCount;
        int ClipperUnitLength = (int)Math.Round(1.0 / Clipper2MMSCale);
        List<(double,double)> orientation2contourDistance = new List<(double,double)> ();
        for (int i = 0; i < rayCount; i++)
        {
            var rayDirection = RotateNormal(new Point64(ClipperUnitLength,0), i * angleStep);
            var rayVector = new Point64(rayDirection, maxRayLength);
            var RayEnd = new Point64(origin.X + rayVector.X, origin.Y + rayVector.Y);
            Clipper64 clipper = new Clipper64();
            Paths64 closedSolution = new Paths64();
            Paths64 rayInsideTopLayer = new Paths64();

            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, RayEnd }));
            clipper.AddClip(layerRegion.ContourAndHoles);
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideTopLayer);
            GetConnectedPath(rayInsideTopLayer, origin, out var connectedRayEnd);
            double firstContourIntersection = Math.Sqrt(Clipper.DistanceSqr(origin, connectedRayEnd)) * Clipper2MMSCale;
            orientation2contourDistance.Add((i*angleStep,firstContourIntersection));
        }

        return new SingleLayerRayCastResult(orientation2contourDistance);

    }


    public SegmentedRayRep ComputeSegmentedRayRep(Point64 origin, RayRep rayRep, int downFaceDivisions, LayerRegion layerRegion, int rayCount, double maxRayLength)
    {
        //segments should always be at the tip, et the anchor point and a variable number in beteen

        var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), rayRep.Orientation);
        List<RaySegment> segments = new List<RaySegment>();
        for (int i = 0; i < downFaceDivisions + 2; i++)
        {
            double distanceFromTip = i * rayRep.ClosestMaxRankIntersection / (downFaceDivisions + 1.0);
            Point64 analysisOrigin = origin + new Point64(rayDirection, distanceFromTip);
            var analysis = ComputSingleLayerRayCastInAllDirections(analysisOrigin, layerRegion, rayCount, maxRayLength);

            double s = distanceFromTip / rayRep.ClosestMaxRankIntersection;
            double approximateRank = s*rayRep.MaxRank+(1.0-s)*1.0;

            segments.Insert(0, new RaySegment(distanceFromTip, approximateRank, analysis)); //the final ordering should be from anchor to tip

        }


        Point2D originmm = new Point2D(origin.X*Clipper2MMSCale, origin.Y*Clipper2MMSCale);
        return new SegmentedRayRep(originmm, rayRep.ClosestMaxRankIntersection, rayRep.ClosestContourIntersection, segments,rayRep.MaxRank, rayRep.Orientation);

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