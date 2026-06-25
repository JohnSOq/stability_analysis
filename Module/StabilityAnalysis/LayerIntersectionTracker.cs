using Clipper2Lib;

namespace StabilityAnalysis;

public class LayerIntersectionTracker
{
    public List<Paths64> LayerBucket;
    public int MaxDownFaceRank;

    public LayerIntersectionTracker(int maxDownFaceRank)
    {
        MaxDownFaceRank = maxDownFaceRank;
        LayerBucket = new List<Paths64>();
    }

    public Paths64 GetMidLayer()
    {
        return LayerBucket[0];
    }

    public Paths64 GetTopLayer()
    {
        return LayerBucket.Last();
    }

    public Paths64 GetOuterRankContour(int rank)
    {
        int index = Math.Max(0, LayerBucket.Count-1 - rank);
        return LayerBucket[index];
    }

    public List<Paths64> GetPaddedLayerBucket()
    {
        if (LayerBucket.Count < MaxDownFaceRank)
        {
            List<Paths64> padding = new List<Paths64>();
            for (int i = 0; i < MaxDownFaceRank-LayerBucket.Count; i++)
            {
                padding.Add(LayerBucket[0]);
            }
            return padding.Concat(LayerBucket).ToList();
        }
        else
        {
            return LayerBucket;
        }
    }

    public void UpdateBucket(Paths64 newLayer)
    {
        //Step 1: remove the first layer if we exceed the tracking size. if we have max down face rank 2, we need to track 3 layers.
        if (LayerBucket.Count > MaxDownFaceRank)
        {
            LayerBucket.RemoveAt(0);
        }
            
        //Step 2: intersect all exisiting layers with the new layer.

        for (int i = 0; i < LayerBucket.Count; i++)
        {
            Clipper64 clipper = new Clipper64();

            clipper.AddSubject(LayerBucket[i]);
            clipper.AddClip(newLayer);
            Paths64 closedSolution = new Paths64();
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution);
            LayerBucket[i] = closedSolution;
        }

        //Step 3: add the new layer to the bucket  
        LayerBucket.Add(newLayer);

    }
}