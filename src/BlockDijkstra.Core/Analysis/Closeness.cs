using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Analysis
{
    /// <summary>
    /// Closeness centrality as a post-pass over the APSP distance matrix: 1 / sum of distances to
    /// all reachable cells (0 when nothing is reachable). It depends on distances only, so the blocked
    /// and the classical solver give the same closeness (Figure 6 of the paper).
    /// </summary>
    public static class Closeness
    {
        public static float[] Compute(ApspResult result, TiledGrid grid)
        {
            int n = result.N;
            var closeness = new float[n];

            for (int i = 0; i < n; i++)
            {
                if (grid.Grid[grid.InnerGridIds[i]] == 1) continue;

                float sum = 0;

                for (int j = 0; j < n; j++)
                {
                    if (i == j) continue;

                    var d = result.Dist[i * n + j];

                    if (!float.IsInfinity(d))
                        sum += d;
                }

                closeness[i] = sum > 0 ? 1f / sum : 0f;
            }

            return closeness;
        }
    }
}
