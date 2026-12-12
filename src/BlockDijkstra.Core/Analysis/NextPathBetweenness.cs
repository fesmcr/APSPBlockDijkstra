using System;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Analysis
{
    /// <summary>
    /// Betweenness over the single shortest path recorded in an APSP result's Next matrix
    /// (the path-based betweenness compared in Figures 7 and 8 of the paper). A
    /// single-predecessor Brandes-style back-pass: because only one of several equal-length shortest
    /// paths is counted — whichever Next recorded — the values reflect the concrete path geometry of
    /// the solver that produced the result, and differ between solvers (Classic/Blocked/Floyd-Warshall)
    /// on tie-heavy grids as well as from canonical Brandes.
    ///
    /// Works on the result of any solver.
    /// </summary>
    public static class NextPathBetweenness
    {
        /// <summary>
        /// Width of a distance bucket. A step costs at least TiledGrid.CellDirectDist,
        /// so a cell and its predecessor are at least that far apart. The width is a little
        /// smaller, so that rounding of the stored distances cannot put both into one bucket.
        /// </summary>
        const float BucketWidth = TiledGrid.CellDirectDist * 0.99f;

        public static float[] Compute(ApspResult result, TiledGrid grid)
        {
            int n = result.N;
            var dist = result.Dist;
            var next = result.Next;

            var bc = new float[n];
            var delta = new int[n];
            var bucketOf = new int[n];     // cell -> its bucket for the current source, -1 = unreachable
            var order = new int[n];        // reachable cells of the current source, nearest bucket first
            var bucketStart = new int[64];

            for (int source = 0; source < n; source++)
            {
                if (grid.Grid[grid.InnerGridIds[source]] == 1) continue;

                int row = source * n;

                // The back-pass needs every cell before its predecessor, not a full order by
                // distance. The predecessor is always in an earlier bucket, and cells of one
                // bucket never depend on each other, so a counting sort by bucket is enough.
                int lastBucket = 0;
                for (int j = 0; j < n; j++)
                {
                    var d = dist[row + j];
                    if (float.IsInfinity(d))
                    {
                        bucketOf[j] = -1;
                        continue;
                    }

                    int bucket = (int)(d / BucketWidth);
                    bucketOf[j] = bucket;
                    if (bucket > lastBucket) lastBucket = bucket;
                }

                if (bucketStart.Length < lastBucket + 2)
                    bucketStart = new int[Math.Max(lastBucket + 2, bucketStart.Length * 2)];
                Array.Clear(bucketStart, 0, lastBucket + 2);

                for (int j = 0; j < n; j++)
                {
                    if (bucketOf[j] >= 0) bucketStart[bucketOf[j] + 1]++;
                }

                for (int b = 1; b <= lastBucket + 1; b++)
                {
                    bucketStart[b] += bucketStart[b - 1];
                }

                int count = bucketStart[lastBucket + 1];

                for (int j = 0; j < n; j++)
                {
                    if (bucketOf[j] >= 0) order[bucketStart[bucketOf[j]]++] = j;
                }

                // walk targets from the farthest bucket to the nearest, pushing counts toward the source
                Array.Clear(delta, 0, n);

                for (int c = count - 1; c >= 0; c--)
                {
                    int current = order[c];
                    int pred = next[row + current];

                    delta[pred] += 1 + delta[current];
                    bc[current] += delta[current];
                }
            }

            return bc;
        }
    }
}
