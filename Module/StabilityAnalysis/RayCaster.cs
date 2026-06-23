using Clipper2Lib;

namespace StabilityAnalysis;

public class RayCaster
{
    private readonly double Clipper2MMSCale;

    public RayCaster(double clipper2MmsCale)
    {
        Clipper2MMSCale = clipper2MmsCale;
    }

    public List<ContourRayCastMM> CreateRayCastAllDirections(Point64 origin, Point64 inwardNormal, List<Paths64> layers,
        int maxDownFaceRank, double maxRayLengths, int rayCount)
    {
        double angleStep = Math.PI* 2 / rayCount;

        List<ContourRayCastMM> rays = new List<ContourRayCastMM>();
        for (int i = 0; i < rayCount; i++)
        {
            var normal = RotateNormal(inwardNormal, i * angleStep);
            var maximumRay = new Point64(normal, maxRayLengths);
            
            rays.Add(CreateContourRayCast2(origin, maximumRay, layers, maxDownFaceRank, i * angleStep));
            
        }

        return rays;

    }

    private Point64 RotateNormal(Point64 originalDirection, double angleRad)
    {
        double cosa = Math.Cos(angleRad);
        double sina = Math.Sin(angleRad);
        return new Point64(originalDirection.X * cosa - originalDirection.Y*sina, originalDirection.Y * cosa+originalDirection.X*sina);
    }


    private ContourRayCastMM CreateContourRayCast2(Point64 origin, Point64 maxRayDirection, List<Paths64> previousLayers,
        int maxDownFaceRank, double angle)
    {
        var originalRay = new Path64(new List<Point64>()
            { origin, new Point64(origin.X + maxRayDirection.X, origin.Y + maxRayDirection.Y) });
        //check where the ray exits C0

        Clipper64 clipper = new Clipper64();

        clipper.AddOpenSubject(originalRay);
        clipper.AddClip(previousLayers.Last());
        Paths64 closedSolution = new Paths64();
        Paths64 openSolution = new Paths64();
        clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);

        Point64 currentRayEnd;

        bool shouldbetrue = GetConnectedPath(openSolution, origin, out currentRayEnd);
        double distance2Contour = Math.Sqrt(Clipper.DistanceSqr(currentRayEnd, origin)) * Clipper2MMSCale;

        // go through previous layers (last to first) and compute intersection. the point closes to the origin is the point where the ray would reach higher rank
        Dictionary<int,double> RankDistances = new Dictionary<int,double>(); //index 0 = distance to end of rank 1
        double lastRankDistance = double.MaxValue;
        double highestRankLengths = 0;
        for (int i = 0; i < previousLayers.Count - 1; i++)
        {
            int rank = previousLayers.Count - i;
            clipper = new Clipper64();
            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, currentRayEnd }));
            clipper.AddClip(previousLayers[i]);
            clipper.Execute(ClipType.Difference, FillRule.NonZero, closedSolution, openSolution);

            bool connectedRayExists = GetConnectedPath(openSolution, origin, out currentRayEnd);

            if (!connectedRayExists)
            {
                //ray is fully contained in the layer, so we can stop and set distance 0 for this and all the smaller ranks
                for (int j = rank-1; j > 0; j--)
                {
                    RankDistances[j] = 0;
                }
                break;
            }
            else // there is a ray segment outside this layer and we have a distance>0 to it.
            {
                double distanceRayEnd = Math.Sqrt(Clipper.DistanceSqr(origin, currentRayEnd)) * Clipper2MMSCale;
                if (distanceRayEnd < distance2Contour)
                {
                    var dist2Rank = distanceRayEnd ;
                    RankDistances[rank] = dist2Rank;
                    lastRankDistance = dist2Rank;
                }
                else
                {
                    RankDistances[rank] = lastRankDistance;
                }
            }
        }

        // add remaining higher ranks in case there are fewer layers than analysed ranks (in first layers)
        int maxRankInLayers = previousLayers.Count-1;
        double maxRankDistance = RankDistances.Any() ? RankDistances[maxRankInLayers+1] : 0;
        for (int i = maxRankInLayers; i < maxDownFaceRank+1; i++)
        {
            RankDistances[i+1] = maxRankDistance;
        }
        Point2D originMM = new Point2D(origin.X * Clipper2MMSCale, origin.Y * Clipper2MMSCale);
        
        return new ContourRayCastMM(RankDistances, distance2Contour, originMM, angle);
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

}