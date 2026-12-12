using System.Collections.Generic;
using System.Threading.Tasks;
using BlockDijkstra.Grid;

namespace BlockDijkstra.Solvers
{
    /// <summary>
    /// All-pairs shortest paths by Floyd–Warshall over the 8-neighbour grid graph (O(n³) time,
    /// O(n²) memory). Slower than ClassicApspDijkstra on large grids, but a fully
    /// deterministic dense baseline; distances match the other solvers, Next resolves ties by
    /// ascending intermediate index (same convention as the tile-local FW). Within each k step the
    /// rows are updated in parallel (row k is read-only during step k, so this is race-free and the
    /// result is identical to the sequential version).
    /// </summary>
    public static class FloydWarshallApsp
    {
        public static ApspResult Run(TiledGrid grid)
        {
            int n = grid.InnerGridIds.Count;
            var dist = new float[n * n];
            var next = new int[n * n];

            for (int i = 0; i < dist.Length; i++)
            {
                dist[i] = float.PositiveInfinity;
                next[i] = i / n;   // by default the cell before the end of a path is its start
            }

            var edges = new List<int>(8);
            var weights = new List<float>(8);

            for (int i = 0; i < n; i++)
            {
                if (grid.Grid[grid.InnerGridIds[i]] == 1) continue;
                dist[i * n + i] = 0;

                edges.Clear();
                weights.Clear();
                grid.GetPixelCoordByGridId(grid.InnerGridIds[i], out int px, out int py);
                ClassicApspDijkstra.CollectNeighbourCells(grid, edges, weights, px, py);

                for (int e = 0; e < edges.Count; e++)
                {
                    int v = grid.InnerIndexByGridId[edges[e]];
                    if (v == -1) continue;
                    dist[i * n + v] = weights[e];
                    next[i * n + v] = i;   // predecessor of v on the edge i->v is i
                }
            }

            for (int k = 0; k < n; k++)
            {
                int kRow = k * n;
                Parallel.For(0, n, i =>
                {
                    float dik = dist[i * n + k];
                    if (float.IsInfinity(dik)) return;

                    int iRow = i * n;
                    for (int j = 0; j < n; j++)
                    {
                        float alt = dik + dist[kRow + j];
                        if (alt < dist[iRow + j])
                        {
                            dist[iRow + j] = alt;
                            next[iRow + j] = next[kRow + j];
                        }
                    }
                });
            }

            return new ApspResult(dist, next, n);
        }
    }
}
