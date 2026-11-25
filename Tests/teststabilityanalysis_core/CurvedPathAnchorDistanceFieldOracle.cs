using StabilityAnalysis;

namespace TestStabilityAnalysis
{
    internal static class AnchorPathFieldOracle
    {
        /// <summary>
        /// The curved path anchor distance at a point of the newest layer the slow way: a shortest path search over
        /// every cell of every layer in the window at once, with the field's own moves, nothing kept from earlier
        /// layers.
        /// </summary>
        public static float BruteForceAt(CurvedPathAnchorDistanceField field, double xMm, double yMm)
        {
            int top = field.SliceCount - 1;
            int start = field.CellAt(top, xMm, yMm);
            if (start < 0)
                return float.PositiveInfinity;
            if (top == 0)
                return 0;
            var best = new Dictionary<(int k, int s), float>();
            var queue = new PriorityQueue<(int k, int s), float>();
            void Reach(int k, int s, float d)
            {
                best[(k, s)] = d;
                queue.Enqueue((k, s), d);
            }
            float Best(int k, int s) => best.TryGetValue((k, s), out float d) ? d : float.PositiveInfinity;
            Reach(top, start, 0);
            while (queue.TryDequeue(out var node, out float d))
            {
                var (k, s) = node;
                if (Best(k, s) < d)
                    continue;
                if (k == 0)
                    return d;
                int below = field.CellBelow(k, s);
                if (below >= 0 && d < Best(k - 1, below))
                    Reach(k - 1, below, d);
                foreach (var (n, cost) in field.MovesWithin(k, s))
                    if (d + cost < Best(k, n))
                        Reach(k, n, d + cost);
            }
            return float.PositiveInfinity;
        }
    }
}
