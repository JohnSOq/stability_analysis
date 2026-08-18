using Clipper2ZLib;
using Microsoft.VisualBasic;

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



    public Point64 CheckRankOfPointAndComputeOfsettedAnalysisPoint(Point64 contourPoint, Point64 inwardNormal,
        List<(double, Paths64)> depthLayers, LayerRegion layerRegion, double contourOffset, double maxUnstableDept, out bool fullyStablePoint,out bool structureTooThin)
    {
        Point64 testPoint;
        //check whether point is also inside stable layer
        var stableLayer = depthLayers.First(t=>t.Item1<maxUnstableDept).Item2;
        testPoint = contourPoint + new Point64(inwardNormal, 0.01); //apply minimum offset to avoid numerical issues
        bool OriginNeedsAnalysis = IsPointOutsideContour(testPoint, stableLayer);
        if (!OriginNeedsAnalysis)
        {
            fullyStablePoint = true;
            structureTooThin = false;
            return contourPoint;
        }

        //find a point with a small offset which is inside the contour
        bool pointOutside = true;
        int reductionCount = 0;
        do
        {
            testPoint = contourPoint + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, layerRegion.ContourAndHoles);
            if (pointOutside)
                contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside && reductionCount < 5);

        if (pointOutside) //just return the contour point, no offset possible
        {
            fullyStablePoint = false;
            structureTooThin = true;
            return contourPoint;
        }

        fullyStablePoint = false;
        structureTooThin = false;
        return testPoint;

    }


    public RankedRayCastResult ComputeRankedRaysInAllDirections(Point64 analysisPoint, List<(double, Paths64)> depthLayers, LayerRegion layerRegion,
         double maxRayLengths, int rayCount, StabilityAnalysisSettings settings)
    {
        //compute ray casts for all directions
        List<MidRayRep> rays = new List<MidRayRep>();
        double angleStep = Math.PI * 2 / rayCount;
        for (int i = 0; i < rayCount; i++)
        {
            var ray =ComputeRay(analysisPoint,  depthLayers, layerRegion, maxRayLengths, i * angleStep);
            if(ray!=null)
                rays.Add(ray);
        }
        double maxDepth = rays.Max(c => c.MaxDepth);

        if (rays.Count == 0)
        {
            return new RankedRayCastResult(
                rays, analysisPoint, 1);
        }

        return new RankedRayCastResult(rays, analysisPoint, maxDepth);
    }

    public bool FindMainStressDirection(Point64 contourPoint, double inwardOrientation, List<Paths64> PaddedLayerBucket, LayerRegion layerRegion,
         double maxRayLengths, int rayCount,  double contourOffset,int rank, ref Point64 origin ,ref double mainDirection,bool weightByDistance)
    {
        //Step 0: Find point inside contour

        mainDirection = inwardOrientation;

        bool pointOutside = true;
        int reductionCount = 0;
        Point64 testPoint;

        do
        {
            testPoint = contourPoint + RotateNormal(new Point64(contourOffset*MM2ClipperScale, 0), inwardOrientation) ;
            pointOutside = IsPointOutsideContour(testPoint, layerRegion.ContourAndHoles);
            if (pointOutside)
                contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside && reductionCount < 5);

        origin = testPoint;

        if (pointOutside)
            return false;

        //Step 2: compute ray casts for all directions
        double angleStep = Math.PI * 2 / rayCount;
        List<(double,double)> directionsWithMidDistance = new List<(double,double)>();
        for (int i = 0; i < rayCount; i++)
        {
            double midDist = GetDistToStableRank(origin, PaddedLayerBucket[PaddedLayerBucket.Count - rank], layerRegion, maxRayLengths, i * angleStep);
            if(midDist>=0)
                directionsWithMidDistance.Add((i * angleStep, midDist));
        }

        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        

        if (directionsWithMidDistance.Count == 0)
        {
            return false;
        }
        //average direction of the relevant rays

        Point64 averageDirection = new Point64();

        foreach (var directionDist in directionsWithMidDistance)
        {
            double scale = weightByDistance ? 1.0 / directionDist.Item2 : 1.0;
            averageDirection += new Point64(RotateNormal(new Point64(MM2ClipperScale, 0), directionDist.Item1), scale);
        }
        
        mainDirection = AngleFromDirection(averageDirection);
        return true;
    }




    public MidRayRep ComputeRay(Point64 origin,  List<(double, Paths64)> depthLayers, LayerRegion layerRegion,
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

        while (!foundAnyMid&&stableIndex<depthLayers.Count-1)
        {
            stableIndex++;
            var stableLayer = depthLayers[stableIndex].Item2;
            clipper = new Clipper64();
            clipper.AddOpenSubject(new Path64(){origin,connectedRayEnd});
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
        
        

        MidRayRep raypRep = null;
        if (foundConnectedMid || foundAnyMid)
        {
            if (foundConnectedMid) // Todo: handle case where no mid is reached anywhere...
            {
                double reachedDepth = depthLayers[stableIndex].Item1;
                raypRep = new MidRayRep( angle,
                    firstContourIntersection,
                    reachedDepth, closestMidIntersection);
            }
            else
            {
                
                //In in this case no higher rank than the origin was reached.
                raypRep = new MidRayRep(angle,
                    firstContourIntersection,
                    0, closestMidIntersection);
            }
        }

        return raypRep;
    }


    public double GetDistToStableRank(Point64 origin, Paths64 stableLayer, LayerRegion layerRegion,
        double maxRayLengths, double angle)
    {
        var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), angle);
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
        //Step 4: compute intersection with the highest rank layer
        
        bool foundAnyMid = false;
        clipper = new Clipper64();
        clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, connectedRayEnd }));
        clipper.AddClip(stableLayer);
        Paths64 rayInsideMid = new Paths64();
        clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideMid);
        foundAnyMid = GetClosestPath(rayInsideMid, origin, out var stablePoint);


        if (foundAnyMid)
        {
            return Math.Sqrt(Clipper.DistanceSqr(origin, stablePoint)) * Clipper2MMSCale;
        }
        else
        {
            return -1;
        }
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


    public SingleLayerRayCastResult ComputSingleLayerRayCastInAllDirections(Point64 origin, Paths64 layerRegion,
        int rayCount, double maxRayLength)
    {
        double angleStep = Math.PI * 2 / rayCount;
        int ClipperUnitLength = (int)Math.Round(1.0 / Clipper2MMSCale);
        List<(double, double)> orientation2contourDistance = new List<(double, double)>();
        for (int i = 0; i < rayCount; i++)
        {
            var rayDirection = RotateNormal(new Point64(ClipperUnitLength, 0), i * angleStep);
            var rayVector = new Point64(rayDirection, maxRayLength);
            var RayEnd = new Point64(origin.X + rayVector.X, origin.Y + rayVector.Y);
            Clipper64 clipper = new Clipper64();
            Paths64 closedSolution = new Paths64();
            Paths64 rayInsideTopLayer = new Paths64();

            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, RayEnd }));
            clipper.AddClip(layerRegion);
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, rayInsideTopLayer);
            GetConnectedPath(rayInsideTopLayer, origin, out var connectedRayEnd);
            double firstContourIntersection = Math.Sqrt(Clipper.DistanceSqr(origin, connectedRayEnd)) * Clipper2MMSCale;
            orientation2contourDistance.Add((i * angleStep, firstContourIntersection));
        }

        return new SingleLayerRayCastResult(orientation2contourDistance);

    }

    public SingleLayerRayCastResult ComputSingleLayerRayCastInAllDirections(Point64 origin, LayerRegion layerRegion,
        int rayCount, double maxRayLength)
    {
        return ComputSingleLayerRayCastInAllDirections(origin, layerRegion.ContourAndHoles, rayCount, maxRayLength);
    }


    public SegmentedRayRep ComputeSegmentedRayRep(Point64 origin, int downFaceDivisions,List<Paths64> layers, LayerRegion layerRegion, int rayCount, double maxRayLength, double inwardDirection, double offset)
    {


        //Step 1: compute the main direction of the local cantilever. it should be something like the average direction in which mid intersection can be found...
        bool foundGoodDirection = false;
        int directionRank = layers.Count;
        double mainDirection = inwardDirection;
        var analysisPoint = origin;
        while (!foundGoodDirection&&directionRank>1)
        {
            foundGoodDirection = FindMainStressDirection(origin, inwardDirection, layers, layerRegion, maxRayLength, rayCount,
                offset,directionRank, ref analysisPoint, ref mainDirection,false);
            directionRank--;
        }




        //Step 2: compute the full rank ray in the main direction
        Point2D originmm = new Point2D(analysisPoint.X * Clipper2MMSCale, analysisPoint.Y * Clipper2MMSCale);
        FullRankRayRep fullRankMainRay =
            ComputeFullRankRay(analysisPoint, layers, layerRegion, maxRayLength, mainDirection);
        int maxReachedRank = fullRankMainRay.RankToDistance.Keys.Max();
        double distanceToMaxRank = fullRankMainRay.RankToDistance[maxReachedRank];

        if (fullRankMainRay.OriginRank > 3)
        {
            return new SegmentedRayRep(originmm, 0,fullRankMainRay.ClosestContourIntersection,new List<RaySegment>(),maxReachedRank, mainDirection);
        }



        //segments should always be at the tip, et the anchor point and a variable number in beteen
        List<RaySegment> segments = new List<RaySegment>();
        var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), mainDirection);
        for (int i = 0; i < downFaceDivisions + 2; i++)
        {
            double distanceFromTip =  i * distanceToMaxRank / (downFaceDivisions + 1.0);
            Point64 analysisOrigin = analysisPoint+ new Point64(rayDirection, distanceFromTip);
            var analysis = ComputSingleLayerRayCastInAllDirections(analysisOrigin, layerRegion, rayCount, maxRayLength);

            double s = distanceFromTip / (distanceToMaxRank );
            double approximateRank = s*maxReachedRank+(1.0-s)*fullRankMainRay.OriginRank;

            segments.Insert(0, new RaySegment(distanceFromTip, approximateRank, analysis)); //the final ordering should be from anchor to tip

        }

        
        return new SegmentedRayRep(originmm, distanceToMaxRank, fullRankMainRay.ClosestContourIntersection, segments,maxReachedRank, mainDirection);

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



    public FactorizedRankedRayCastResult FactorizeRankedRayCastResut(RankedRayCastResult originalResult,
        LayerRegion layerRegion, Paths64 maxRankContour, int rayCount, double maxRayLength, double contourOffset)
    {
        List<FactorizedMidRayRep> factorizedRays = new List<FactorizedMidRayRep>();

        foreach (var originalResultRay in originalResult.Rays)
        {
            var rayDirection = RotateNormal(new Point64(MM2ClipperScale, 0), originalResultRay.Orientation);
            //center of down facing point
            //var centerDistanceFromOrigin =Math.Max(0, 0.5 * originalResultRay.ClosestMaxRankIntersection - contourOffset);
            //var centerPoint = originalResult.rayCastOrigin+new Point64(rayDirection, centerDistanceFromOrigin);
            var centerResult = ComputSingleLayerRayCastInAllDirections(originalResult.rayCastOrigin, layerRegion, rayCount, maxRayLength);
            double centerFactor = factorizeShrinkage(originalResultRay.Orientation, centerResult);

            //mid intersection
            var midIntersectionPoint = originalResult.rayCastOrigin + new Point64(rayDirection, originalResultRay.ClosestMaxDepthIntersection+0.05);
            var midIntersectionResult = ComputSingleLayerRayCastInAllDirections(midIntersectionPoint, maxRankContour, rayCount, maxRayLength);
            double midIntersectionfactor = factorizeShrinkage(originalResultRay.Orientation, midIntersectionResult);

            factorizedRays.Add(new FactorizedMidRayRep(originalResultRay,midIntersectionfactor,centerFactor));
        }
        return new FactorizedRankedRayCastResult(factorizedRays, originalResult.rayCastOrigin, originalResult.StableDepth);
    }

    private double factorizeShrinkage(double inwardOrientation, SingleLayerRayCastResult rayCasts)
    {


        if (rayCasts.Orientation2ClosesContourIntersection.Count == 0)
            return 0.0; // neutral

        double eps = 1e-12;

        double num = rayCasts.Orientation2ClosesContourIntersection
            .Sum(t => Math.Cos(t.Item1 - inwardOrientation) * t.Item2);

        double den = rayCasts.Orientation2ClosesContourIntersection
            .Sum(t => Math.Abs(Math.Cos(t.Item1 - inwardOrientation) * t.Item2));

        if (den < eps)
            return 0.0; // no directional signal

        return num / den; // in [-1, 1]

    }


}