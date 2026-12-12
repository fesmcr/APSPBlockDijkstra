using System;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Analysis
{
    /// <summary>
    /// Boolean all-shortest-path betweenness — plain reference implementation. For every ordered pair
    /// (s, t), adds 1 to each intermediate cell v that lies on any equal-length shortest path, i.e.
    /// d(s,v) + d(v,t) == d(s,t) (endpoints excluded, no sigma weighting). Every pair lights up the
    /// whole range of shortest-path cells (Figure 7e of the paper); overlapping ranges give the crisp
    /// intersecting figures.
    ///
    /// This is the straightforward O(n^3) triple loop — clear but slow. BooleanBetweennessOptimized
    /// computes byte-for-byte identical values via a bitset DAG pass (~O(n^3 / 64)).
    /// </summary>
    public static class BooleanBetweenness
    {
        const float TieEpsilon = 1e-3f;

        public static float[] Compute(ApspResult result, TiledGrid grid)
        {
            int n = result.N;
            var d = result.Dist;
            var bc = new float[n];

            for (int s = 0; s < n; s++)
            {
                if (grid.Grid[grid.InnerGridIds[s]] == 1) continue;

                for (int t = 0; t < n; t++)
                {
                    if (s == t || grid.Grid[grid.InnerGridIds[t]] == 1) continue;

                    float dST = d[s * n + t];
                    if (float.IsInfinity(dST)) continue;

                    for (int v = 0; v < n; v++)
                    {
                        if (v == s || v == t || grid.Grid[grid.InnerGridIds[v]] == 1) continue;

                        float dSV = d[s * n + v];
                        if (float.IsInfinity(dSV)) continue;
                        float dVT = d[v * n + t];
                        if (float.IsInfinity(dVT)) continue;

                        // v is on some shortest s->t path?
                        if (Math.Abs(dSV + dVT - dST) <= TieEpsilon)
                            bc[v] += 1;
                    }
                }
            }

            return bc;
        }
    }
}
