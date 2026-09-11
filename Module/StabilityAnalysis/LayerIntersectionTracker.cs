using Clipper2ZLib;
using System.Threading.Tasks;

namespace StabilityAnalysis;

public class LayerIntersectionTracker
{
    public List<double> bucketDepths;
    public List<Paths64> LayerBucket;
    public double MaxDepth;
    private List<(double, double)> Depth2Resolution; //item 1: upper limit of the range where layers difference should be less than item2.

    // The bucket entries are all intersected with the current top layer, so none of them can describe
    // material that lies beyond the current contour. These are the same layers before any intersection,
    // which is the only thing that can tell whether the part continues outwards further down.
    private List<double> sliceDepths;
    private List<Paths64> rawSlices;

    public LayerIntersectionTracker(double maxDepth,List<(double,double)> depth2Resolution)
    {
        MaxDepth = maxDepth;
        LayerBucket = new List<Paths64>();
        bucketDepths = new List<double>();
        rawSlices = new List<Paths64>();
        sliceDepths = new List<double>();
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

    /// <summary>
    /// The tracked layers as they were sliced, without any intersection, ordered deepest first (the last
    /// entry is the current layer at depth 0) to match GetDepthLayerBucket.
    /// </summary>
    public List<(double depth, Paths64 slice)> GetRawSlices()
    {
        var output = new List<(double, Paths64)>(rawSlices.Count);
        for (int i = 0; i < rawSlices.Count; i++)
            output.Add((sliceDepths[i], rawSlices[i]));
        return output;
    }

    public void InitBucket(Paths64 initialLayer, double layerHeight)
    {
        int layers = (int)Math.Ceiling(MaxDepth/ layerHeight)+1;
        for (int i = 0; i < layers; i++)
        {
            LayerBucket.Insert(0, initialLayer);
            bucketDepths.Insert(0, i * layerHeight);
            rawSlices.Insert(0, initialLayer);
            sliceDepths.Insert(0, i * layerHeight);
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
        // Each bucket entry is intersected against the same newLayer independently: the iterations share no
        // state, so they run in parallel. On a real part this is the bulk of the tracker's cost (~35 bucket
        // entries, each a full Clipper intersection of multi-thousand-vertex layers).
        // Results go into a plain array rather than straight into LayerBucket, because List<T>'s indexer
        // setter also bumps an internal version field - writing distinct indices would not corrupt the
        // elements, but that shared counter would still be a data race.
        var intersected = new Paths64[LayerBucket.Count];
        Parallel.For(0, LayerBucket.Count, i =>
        {
            Clipper64 clipper = new Clipper64();

            clipper.AddSubject(LayerBucket[i]);
            clipper.AddClip(newLayer);
            Paths64 closedSolution = new Paths64();
            clipper.Execute(ClipType.Intersection, FillRule.NonZero, closedSolution);
            intersected[i] = closedSolution;
        });

        for (int i = 0; i < LayerBucket.Count; i++)
            LayerBucket[i] = intersected[i];

        
        
        //step 3: increase all the depths by layerHeight
        for (int i = 0; i < bucketDepths.Count; i++)
        {
            bucketDepths[i] += layerHeight;
        }
        //Step 4: add the new layer to the bucket
        LayerBucket.Add(newLayer);
        bucketDepths.Add(0);

        //Step 4b: same ageing for the un-intersected slices. No coarsening here: the connectivity walk
        //steps down one layer at a time, so it needs every slice it can get.
        if (sliceDepths.Count > 0 && sliceDepths[0] + layerHeight > MaxDepth)
        {
            rawSlices.RemoveAt(0);
            sliceDepths.RemoveAt(0);
        }
        for (int i = 0; i < sliceDepths.Count; i++)
            sliceDepths[i] += layerHeight;
        rawSlices.Add(newLayer);
        sliceDepths.Add(0);

        //Step 5: coarsen layer resolution

        RemoveCoarsenedLayers();
    }

    // The walk runs from the deepest entry towards the current layer, and the current layer (last entry) is
    // always kept. Walking the other way - anchoring on the current layer - looks equivalent but is not:
    // a freshly added layer is then re-examined one layerHeight later, and whenever layerHeight is below the
    // requested resolution it fails the test at that first re-examination and is deleted. Deletion here is
    // permanent, so no layer ever survives long enough to join the ladder, the gap below the current layer
    // grows without bound and the bucket drains to a single entry - which then makes every point look fully
    // supported. Anchoring at the deep end instead lets a new layer age into the ladder: it is only dropped
    // once an older neighbour already covers its depth.
    private void RemoveCoarsenedLayers()
    {
        bool[] coarsenFlags = new bool[LayerBucket.Count];
        int lastNonRemovedIndex = 0;
        for (int i = 1; i < LayerBucket.Count - 1; i++)
        {
            double currentDepth = bucketDepths[i];
            double resolution = Depth2Resolution.Last().Item1>currentDepth ? Depth2Resolution.First(t=> t.Item1 >= currentDepth).Item2 : Depth2Resolution.Last().Item2;

            double heightDiff = bucketDepths[lastNonRemovedIndex]-currentDepth;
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