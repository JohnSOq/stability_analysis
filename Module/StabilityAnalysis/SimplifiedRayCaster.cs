using Clipper2Lib;

namespace StabilityAnalysis;

public class SimplifiedRayCaster
{
    private readonly double Clipper2MMSCale;

    public SimplifiedRayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
    }

    public RayCastAnalysisResult ComputeAnchoredDownfaceCantilevers(Point64 origin, Point64 inwardNormal, List<Paths64> PaddedLayerBucket,
         double maxRayLengths, int rayCount, StabilityAnalysisSettings settings, double contourOffset, int relatedOuterContourIndex)
    {
        //Step 0: Find point inside contour
        bool pointOutside = true;
        int reductionCount = 0;
        Point64 testPoint;
        var TopLayer = PaddedLayerBucket.Last();
        do
        {
            testPoint = origin + new Point64(inwardNormal, contourOffset);
            pointOutside = IsPointOutsideContour(testPoint, TopLayer);
            contourOffset *= 0.66;
            reductionCount++;

        } while (pointOutside&&reductionCount<5);

        if (pointOutside)
            return new RayCastAnalysisResult(new List<CantileverRep>(), false, true, 0, 0,0, origin,0);
        origin = testPoint; 

        //Step 1: check whether this particular point has rank <= maxRankForAnalysis
        var stableLayer = PaddedLayerBucket[0];
        bool OriginNeedsAnalysis = IsPointOutsideContour(origin, stableLayer);

        if(!OriginNeedsAnalysis)
        {
            return new RayCastAnalysisResult(new List<CantileverRep>(), true, false, 0, 0,0, origin,0);
        }
        
        //Step 2: compute ray casts for all directions
        List<CantileverRep> cantilevers = new List<CantileverRep>();
        double angleStep = Math.PI * 2 / rayCount;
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
            GetConnectedPath(openSolution, origin, out var connectedRayEnd);
            double distance2Contour = Math.Sqrt(Clipper.DistanceSqr(origin, connectedRayEnd)) * Clipper2MMSCale;

            if (settings.UseGlobalMaxLength) //override distance to contour with the maximum distance possible in the outer contour of this region
            {
                clipper = new Clipper64();
                clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, RayEnd }));
                clipper.AddClip(TopLayer[relatedOuterContourIndex]);
                clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
                distance2Contour = GetfarthestPoint(openSolution, origin) * Clipper2MMSCale;
            }
            
            //Step 4: compute the ray until the highest available rank is reached in this direction. take the next layer if no intersection is found.
            bool foundAnchorRank = false;
            int stableIndex = -1;
            Point64 stablePoint = new Point64();
            while (!foundAnchorRank && stableIndex < PaddedLayerBucket.Count-1)
            {
                stableIndex++;
                stableLayer = PaddedLayerBucket[stableIndex];
                clipper = new Clipper64();
                clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, connectedRayEnd }));
                clipper.AddClip(stableLayer);

                clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);
                foundAnchorRank = GetClosestPath(openSolution, origin, out stablePoint);
            }

            int stableRank = PaddedLayerBucket.Count - stableIndex;


            double distance2HighestRank = double.MaxValue;
            if (foundAnchorRank) // Todo: handle case where no mid is reached anywhere...
            {
                distance2HighestRank = Math.Sqrt(Clipper.DistanceSqr(origin, stablePoint)) * Clipper2MMSCale;
                double midSectionLength = distance2Contour - distance2HighestRank;

                var thicknessAtAnchorPoint = stableRank * settings.ProcessParameters.LayerThickness + settings.ProcessParameters.MeltPoolDepth;
                //add contour offset
                distance2HighestRank += contourOffset;

                cantilevers.Add(new CantileverRep(distance2HighestRank, settings.ProcessParameters.MeltPoolDepth, thicknessAtAnchorPoint,
                    i * angleStep, midSectionLength, thicknessAtAnchorPoint,stableRank));
            }

            
        }

        //Step 1: check the maximum stable rank across all cantilevers and discarg cantilevers that do not include said rank
        int maxRank = cantilevers.Max(c => c.StableRank);

        var selectedCantilevers = cantilevers.Where(c => c.StableRank == maxRank).ToList();
        double firstMidDistance = selectedCantilevers[0].angleFromMain==0 ? selectedCantilevers[0].DownfacingLengths : double.MaxValue;
        double inwardDistanceContour = cantilevers[0].MidLengths+ cantilevers[0].DownfacingLengths+contourOffset;
        double shortestMidDistance = selectedCantilevers.Min(c => c.DownfacingLengths);

        return new RayCastAnalysisResult(selectedCantilevers, false, false, inwardDistanceContour, firstMidDistance,shortestMidDistance, origin, maxRank);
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
                return true;
            }

            if (pip == PointInPolygonResult.IsInside)
                insideCount++;
        }

        // EvenOdd: odd = inside filled region, even = outside
        return (insideCount % 2) == 0;
    }


}