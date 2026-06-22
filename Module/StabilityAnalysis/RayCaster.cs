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
        int maxRank, double maxRayLengths, int rayCount)
    {
        double angleStep = Math.PI* 2 / rayCount;

        List<ContourRayCastMM> rays = new List<ContourRayCastMM>();
        for (int i = 0; i < rayCount; i++)
        {
            var normal = RotateNormal(inwardNormal, i * angleStep);
            var maximumRay = new Point64(normal, maxRayLengths);
            
            rays.Add(CreateContourRayCast2(origin, maximumRay, layers, maxRank, i * angleStep));
            
        }

        return rays;

    }

    private Point64 RotateNormal(Point64 originalDirection, double angleRad)
    {
        double cosa = Math.Cos(angleRad);
        double sina = Math.Sin(angleRad);
        return new Point64(originalDirection.X * cosa - originalDirection.Y*sina, originalDirection.Y * cosa+originalDirection.X*sina);
    }


    private ContourRayCastMM CreateContourRayCast2(Point64 origin, Point64 maxRayDirection, List<Paths64> layers,
        int maxRank, double angle)
    {
        var originalRay = new Path64(new List<Point64>()
            { origin, new Point64(origin.X + maxRayDirection.X, origin.Y + maxRayDirection.Y) });
        //check where the ray exits C0

        Clipper64 clipper = new Clipper64();

        clipper.AddOpenSubject(originalRay);
        clipper.AddClip(layers.Last());
        Paths64 closedSolution = new Paths64();
        Paths64 openSolution = new Paths64();
        clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution, openSolution);

        Point64 currentRayEnd;

        bool shouldbetrue = GetConnectedPath(openSolution, origin, out currentRayEnd);
        double distance2Contour = Math.Sqrt(Clipper.DistanceSqr(currentRayEnd, origin)) * Clipper2MMSCale;

        // go through previous layers (last to first) and compute intersection. the point closes to the origin is the point where the ray would reach higher rank
        List<double> RankDistances = new List<double>(); //index 0 = distance to end of rank 1
        double lastRankDistance = double.MaxValue;
        double highestRankLengths = 0;
        for (int i = 0; i < layers.Count - 1; i++)
        {
            clipper = new Clipper64();
            clipper.AddOpenSubject(new Path64(new List<Point64>() { origin, currentRayEnd }));
            clipper.AddClip(layers[i]);
            clipper.Execute(ClipType.Difference, FillRule.NonZero, closedSolution, openSolution);

            bool connectedRayExists = GetConnectedPath(openSolution, origin, out currentRayEnd);

            if (!connectedRayExists)
            {
                //ray is fully contained in the layer, so we can stop and set distance 0 for this and all following ranks
                int remainingRanks = layers.Count - 1 - i;
                RankDistances.InsertRange(0, new double[remainingRanks]);
                break;
            }
            else // there is a ray segment outside thi layer and we have a distance>0 to it.
            {
                double distanceRayEnd = Math.Sqrt(Clipper.DistanceSqr(origin, currentRayEnd)) * Clipper2MMSCale;
                if (distanceRayEnd < distance2Contour)
                {
                    var dist2Rank = distanceRayEnd ;
                    RankDistances.Insert(0, dist2Rank);
                    lastRankDistance = dist2Rank;
                    if (i == 0)
                    {

                    }
                }
                else
                {
                    RankDistances.Insert(0, lastRankDistance);
                }
            }
        }

        // add remaining higher ranks in case there are fewer layers than analysed ranks (in first layers)
        double maxRankDistance = RankDistances.Any() ? RankDistances.Last() : 0;
        for (int i = layers.Count; i < maxRank; i++)
        {
            RankDistances.Add(maxRankDistance);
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