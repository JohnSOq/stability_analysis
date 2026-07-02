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
            return new RankedRayCastResult(new List<MidRayRep>(), true, false, 0, 0, 0, contourPoint, 0,false, contourOffset);
        }
        
        do
        {
            testPoint = contourPoint + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, TopLayer);
            if(pointOutside)
                contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside&&reductionCount<5);

        if (pointOutside)
            return new RankedRayCastResult(new List<MidRayRep>(), false, true, 0, 0,0, contourPoint,0,false, contourOffset);
        contourPoint = testPoint; 

        

        
        
        //Step 2: compute ray casts for all directions
        List<MidRayRep> rays = new List<MidRayRep>();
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
                unsupported: true, contourOffset);
        }

        return new RankedRayCastResult(rays, false, false, inwardDistanceContour, firstMidDistance,shortestMidDistance, contourPoint, maxRank, false,contourOffset);
    }

    public MidRayRep ComputeRay(Point64 origin,  List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
        double maxRayLengths, double angle)
    {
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
            var stableLayer = PaddedLayerBucket[stableIndex];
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

        MidRayRep raypRep = null;
        if (foundConnectedMid || foundAnyMid)
        {
            if (foundConnectedMid) // Todo: handle case where no mid is reached anywhere...
            {
                raypRep = new MidRayRep(lastContourIntersection, angle,
                    firstContourIntersection,
                    stableRank, closestMidIntersection, true);
            }
            else
            {
                //In in this case no higher rank than the origin was reached.
                raypRep = new MidRayRep(lastContourIntersection,angle,
                    firstContourIntersection,
                    stableRank, closestMidIntersection, false);
            }
        }

        return raypRep;
    }

    public FullRankRayRep ComputeFullRankRay(Point64 origin, List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
        double maxRayLengths, double angle)
    {
        var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), angle);
        var rayVector = new Point64(rayDirection, maxRayLengths);
        var RayEnd = new Point64(origin.X + rayVector.X, origin.Y + rayVector.Y);

        //Step 1: compute the rank of the origin point. We rely on the fact that we are in the last layer.
        int originRank = 1;
        while (originRank < PaddedLayerBucket.Count)
        {
            int testRank = originRank + 1;
            var testContour = PaddedLayerBucket[PaddedLayerBucket.Count- testRank]; //with rank 1 we need to check whether we are inside the second last layer

            bool pointOutsideTestRank = IsPointOutsideContour(origin, testContour);
            if (pointOutsideTestRank)
            {
                break;
            }
            originRank++;
        }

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
        Dictionary<int,double> rank2Distance = new Dictionary<int,double>();

        while (stableIndex < PaddedLayerBucket.Count - originRank)
        {
            stableIndex++;
            var stableLayer = PaddedLayerBucket[stableIndex];
            clipper = new Clipper64();
            clipper.AddOpenSubject(rayInsideTopLayer);
            clipper.AddClip(stableLayer);
            Paths64 rayInsideMid = new Paths64();
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideMid);
            foundAnyMid = GetClosestPath(rayInsideMid, origin, out var stablePoint);
            int rank = PaddedLayerBucket.Count - stableIndex;

            if (foundAnyMid)
            {
                //Check distance and compare to firstContourIntersection
                rank2Distance[rank] = Math.Sqrt(Clipper.DistanceSqr(origin, stablePoint)) * Clipper2MMSCale;
            }
        }

        for (int i = 1; i <= originRank; i++)
        {
            rank2Distance[i] = 0;
        }
        return new FullRankRayRep(rank2Distance, angle, firstContourIntersection);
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


    public SegmentedRayRep ComputeSegmentedRayRep(RankedRayCastResult rankedResult, int downFaceDivisions,List<Paths64> layers, LayerRegion layerRegion, int rayCount, double maxRayLength, double inwardDirection)
    {
        //Step 1 compute the main ray direction, which is the one closest to mid

        int maxRank = rankedResult.Rays.Max(r => r.MaxRank);

        var stableRays = rankedResult.Rays.Where(r => r.MaxRank == maxRank).ToList();

        double minDistanceToMid = double.MaxValue;
        double mainDirection = 0;
        foreach (var resultRay in stableRays)
        {
            if (resultRay.DirectionConnectionToMid && resultRay.ClosestMaxRankIntersection < minDistanceToMid)
            {
                minDistanceToMid = resultRay.ClosestMaxRankIntersection;
                mainDirection = resultRay.Orientation;
            }
        }

        mainDirection = inwardDirection;


        //Step 2: compute the full rank ray in the main direction

        FullRankRayRep fullRankMainRay =
            ComputeFullRankRay(rankedResult.rayCastOrigin, layers, layerRegion, maxRayLength, mainDirection);
        int maxReachedRank = fullRankMainRay.RankToDistance.Keys.Max();
        double distanceToMaxRank = fullRankMainRay.RankToDistance[maxReachedRank];

        //Step 3: convert RankedRayCastResult to tip segment
        List<RaySegment> segments = new List<RaySegment>();
        SingleLayerRayCastResult singleLayerResult = new SingleLayerRayCastResult(rankedResult.Rays.Select(r=>(r.Orientation,r.ClosestContourIntersection)).ToList());
        segments.Add(new RaySegment(rankedResult.offSetFromContour,fullRankMainRay.OriginRank,singleLayerResult));

        //insert offsetSegment
        singleLayerResult = new SingleLayerRayCastResult(new List<(double, double)>(){(mainDirection,10)});
        segments.Add(new RaySegment(0, 1, singleLayerResult)); //We do not have the actual contour rank... I assume 1 for now...
        

        //segments should always be at the tip, et the anchor point and a variable number in beteen

        var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), mainDirection);
        for (int i = 1; i < downFaceDivisions + 2; i++)
        {
            double distanceFromTip = rankedResult.offSetFromContour+ i * distanceToMaxRank / (downFaceDivisions + 1.0);
            Point64 analysisOrigin = rankedResult.rayCastOrigin + new Point64(rayDirection, distanceFromTip);
            var analysis = ComputSingleLayerRayCastInAllDirections(analysisOrigin, layerRegion, rayCount, maxRayLength);

            double s = distanceFromTip / (distanceToMaxRank + rankedResult.offSetFromContour);
            double approximateRank = s*maxReachedRank+(1.0-s)*fullRankMainRay.OriginRank;

            segments.Insert(0, new RaySegment(distanceFromTip, approximateRank, analysis)); //the final ordering should be from anchor to tip

        }

        var origin = rankedResult.rayCastOrigin;
        Point2D originmm = new Point2D(origin.X*Clipper2MMSCale, origin.Y*Clipper2MMSCale);
        return new SegmentedRayRep(originmm, distanceToMaxRank, fullRankMainRay.ClosestContourIntersection+rankedResult.offSetFromContour, segments,maxReachedRank, mainDirection);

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