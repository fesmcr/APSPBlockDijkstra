using System;
using System.Collections.Generic;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Analysis
{
    /// <summary>
    /// Fast boolean all-shortest-path betweenness — the bitset/DAG optimization of
    /// BooleanBetweenness. Produces byte-for-byte identical values, but instead of the
    /// O(n^3) triple loop it walks the shortest-path DAG of each source once.
    ///
    /// Key equivalence: a cell t is DAG-reachable from v (following edges from a to b with
    /// d(s,b) = d(s,a) + w) if and only if d(s,v) + d(v,t) = d(s,t) — i.e. v is on some shortest s-t path.
    /// So per source we compute, for every v, the set of targets reachable from v in the DAG
    /// (a reverse pass in order of decreasing distance, unioning children via 64-bit word-parallel
    /// bitsets) and count them. Cost ~O(n^3 / 64) word ops instead of O(n^3) scalar.
    /// </summary>
    public static class BooleanBetweennessOptimized
    {
        const float TieEpsilon = 1e-3f;

        public static float[] Compute(ApspResult result, TiledGrid grid)
        {
            int n = result.N;
            var dist = result.Dist;
            int words = (n + 63) >> 6;

            var bc = new float[n];

            // reach[v * words ..] = bitset of DAG-descendants of v (including v); reused across sources.
            var reach = new ulong[(long)n * words];
            var tmask = new ulong[words];        // targets of the current source
            var order = new int[n];              // reachable free cells of the current source
            var key = new float[n];              // sort keys (negated distance -> descending)

            var edges = new List<int>(8);
            var weights = new List<float>(8);

            for (int s = 0; s < n; s++)
            {
                if (grid.Grid[grid.InnerGridIds[s]] == 1) continue;
                int sRow = s * n;

                // gather reachable free cells + build the target mask
                int cnt = 0;
                Array.Clear(tmask, 0, words);
                for (int j = 0; j < n; j++)
                {
                    float d = dist[sRow + j];
                    if (float.IsInfinity(d)) continue;
                    if (grid.Grid[grid.InnerGridIds[j]] == 1) continue;

                    order[cnt] = j;
                    key[cnt] = -d;               // ascending sort of -d == descending distance
                    cnt++;

                    if (j != s)
                        tmask[j >> 6] |= 1UL << (j & 63);
                }

                // children (greater distance) must be processed before their parents
                Array.Sort(key, order, 0, cnt);

                for (int oi = 0; oi < cnt; oi++)
                {
                    int v = order[oi];
                    int vBase = v * words;
                    Array.Clear(reach, vBase, words);

                    float dv = dist[sRow + v];

                    // union the reach sets of v's DAG-children (neighbours one shortest step farther)
                    grid.GetPixelCoordByGridId(grid.InnerGridIds[v], out int px, out int py);
                    edges.Clear();
                    weights.Clear();
                    ClassicApspDijkstra.CollectNeighbourCells(grid, edges, weights, px, py);

                    for (int i = 0; i < edges.Count; i++)
                    {
                        int c = grid.InnerIndexByGridId[edges[i]];
                        if (c == -1) continue;

                        float dc = dist[sRow + c];
                        if (float.IsInfinity(dc)) continue;
                        if (Math.Abs(dc - (dv + weights[i])) > TieEpsilon) continue; // not a DAG edge

                        int cBase = c * words;
                        for (int w = 0; w < words; w++) reach[vBase + w] |= reach[cBase + w];
                    }

                    reach[vBase + (v >> 6)] |= 1UL << (v & 63);   // v reaches itself

                    if (v == s) continue;        // source is never an intermediate

                    // Count targets t (this source s) that lie beyond v on a shortest path — i.e. the
                    // pairs (s, t) whose shortest route passes through v. Summed over all sources,
                    // bc[v] becomes the number of ordered (s, t) pairs straddling v: the combinatorial
                    // "pick one endpoint on each side of v" count. On a straight corridor it collapses
                    // to i·(n-1-i) — the same left×right product as the variance of a binomial /
                    // Bernoulli, p·(1-p): a parabola peaking at the middle (the most "through" cell).
                    int count = 0;

                    for (int w = 0; w < words; w++)
                        count += PopCount(reach[vBase + w] & tmask[w]);

                    // Exclude v itself
                    if ((tmask[v >> 6] & (1UL << (v & 63))) != 0) 
                        count -= 1;

                    bc[v] += count;
                }
            }

            return bc;
        }

        // Claude magic 0_0 to count bits equal 1
        static int PopCount(ulong x)
        {
            x -= (x >> 1) & 0x5555555555555555UL;
            x = (x & 0x3333333333333333UL) + ((x >> 2) & 0x3333333333333333UL);
            x = (x + (x >> 4)) & 0x0f0f0f0f0f0f0f0fUL;
            return (int)((x * 0x0101010101010101UL) >> 56);
        }
    }
}
