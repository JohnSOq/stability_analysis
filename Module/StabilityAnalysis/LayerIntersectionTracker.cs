using Clipper2ZLib;

namespace StabilityAnalysis;

public class LayerIntersectionTracker
{
    public List<double> bucketDepths;
    public List<Paths64> LayerBucket;
    public double MaxDepth;
    private List<(double, double)> Depth2Resolution; //item 1: upper limit of the range where layers difference should be less than item2.



    public LayerIntersectionTracker(double maxDepth,List<(double,double)> depth2Resolution)
    {
        MaxDepth = maxDepth;
        LayerBucket = new List<Paths64>();
        bucketDepths = new List<double>();
        Depth2Resolution = depth2Resolution;
    }
    
    public List<(double,Paths64)> GetDepthLayerBucket()
    {
        List<(double, Paths64)> output = new List<(double,Paths64)>();
        for (int i = 0; i < LayerBucket.Count; i++)
        {
            output.Add((bucketDepths[i], LayerBucket[i]));
        }

        return output;
    }

    public void InitBucket(Paths64 initialLayer, double layerHeight)
    {
        int layers = (int)Math.Ceiling(MaxDepth/ layerHeight)+1;
        for (int i = 0; i < layers; i++)
        {
            LayerBucket.Insert(0, initialLayer);
            bucketDepths.Insert(0, i * layerHeight);
        }
        RemoveCoarsenedLayers();

    }

    public void UpdateBucket(Paths64 newLayer,double layerHeight)
    {
        //Step 1: remove the first layer if we exceed the tracking size. if we have max down face rank 2, we need to track 3 layers.
        if (bucketDepths[0]+layerHeight > MaxDepth)
        {
            LayerBucket.RemoveAt(0);
            bucketDepths.RemoveAt(0);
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

        
        
        //step 3: increase all the depths by layerHeight
        for (int i = 0; i < bucketDepths.Count; i++)
        {
            bucketDepths[i] += layerHeight;
        }
        //Step 4: add the new layer to the bucket  
        LayerBucket.Add(newLayer);
        bucketDepths.Add(0);


        //Step 5: coarsen layer resolution

        RemoveCoarsenedLayers();
    }

    private void RemoveCoarsenedLayers()
    {
        bool[] coarsenFlags = new bool[LayerBucket.Count];
        int lastNonRemovedIndex = LayerBucket.Count - 1;
        for (int i = LayerBucket.Count-2; i>=0; i--)
        {
            double currentDepth = bucketDepths[i];
            double resolution = Depth2Resolution.Last().Item1>currentDepth ? Depth2Resolution.First(t=> t.Item1 >= currentDepth).Item2 : Depth2Resolution.Last().Item2;

            double heightDiff = currentDepth-bucketDepths[lastNonRemovedIndex];
            if (heightDiff < resolution)
            {
                coarsenFlags[i] = true;
            }
            else
            {
                lastNonRemovedIndex = i;
            }
        }

        var newDepths = new List<double>();
        var newLayers = new List<Paths64>();

        for (int i = 0; i < LayerBucket.Count; i++)
        {
            if(!coarsenFlags[i])
            {
                newDepths.Add(bucketDepths[i]);
                newLayers.Add(LayerBucket[i]);
            }
        }

        bucketDepths = newDepths;
        LayerBucket = newLayers;
    }
}