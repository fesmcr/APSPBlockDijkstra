using System.Collections;
using System.Collections.Generic;
using System.Threading.Tasks;
using BlockDijkstra.Grid;
using Priority_Queue;

namespace BlockDijkstra.Solvers
{
    /// <summary>
    /// Baseline ("no blocks" in the paper): one Dijkstra with a priority queue per source cell
    /// over the 8-neighbour grid.
    /// The per-source solves are independent (each writes only its own matrix row), so they can run
    /// in parallel; the result is identical to the sequential version. For a time comparison with
    /// the blocked solver, which runs on one thread, pass parallel: false.
    /// </summary>
    public static class ClassicApspDijkstra
    {
        public static ApspResult Run(TiledGrid grid, bool parallel = true)
        {
            int n = grid.InnerGridIds.Count;
            var dist = new float[n * n];
            var next = new int[n * n];

            for (int i = 0; i < dist.Length; i++)
            {
                dist[i] = float.PositiveInfinity;
                next[i] = i / n;
            }

            if (!parallel)
            {
                var edges = new List<int>(8);
                var weights = new List<float>(8);
                for (int source = 0; source < n; source++)
                    SingleSource(grid, dist, next, source, n, edges, weights);

                return new ApspResult(dist, next, n);
            }

            Parallel.For(0, n,
                () => (edges: new List<int>(8), weights: new List<float>(8)),
                (source, _, buffers) =>
                {
                    SingleSource(grid, dist, next, source, n, buffers.edges, buffers.weights);
                    return buffers;
                },
                _ => { });

            return new ApspResult(dist, next, n);
        }

        /// <summary>Single-source Dijkstra writing into the row of the source cell in the matrices.</summary>
        public static void SingleSource(TiledGrid grid, float[] dist, int[] next, int source, int n,
            List<int> edges = null, List<float> weights = null)
        {
            if (grid.Grid[grid.InnerGridIds[source]] == 1)
                return;

            edges = edges ?? new List<int>(8);
            weights = weights ?? new List<float>(8);

            var visited = new BitArray(n);
            // no decrease-key: improved nodes are re-enqueued, so up to 8n entries can coexist
            var heap = new FastPriorityQueue<DijkstraNode>(n * 8 + 1);

            heap.Enqueue(new DijkstraNode(source), 0);
            dist[source * n + source] = 0;

            while (heap.Count > 0)
            {
                var current = heap.Dequeue();
                if (visited[current.Id]) continue;

                edges.Clear();
                weights.Clear();
                grid.GetPixelCoordByGridId(grid.InnerGridIds[current.Id], out int pixelX, out int pixelY);
                CollectNeighbourCells(grid, edges, weights, pixelX, pixelY);

                for (int i = 0; i < edges.Count; i++)
                {
                    int v = grid.InnerIndexByGridId[edges[i]];
                    if (v == -1 || visited[v]) continue;

                    float newDist = dist[source * n + current.Id] + weights[i];
                    if (newDist < dist[source * n + v])
                    {
                        dist[source * n + v] = newDist;
                        next[source * n + v] = current.Id;
                        heap.Enqueue(new DijkstraNode(v), newDist);
                    }
                }

                visited[current.Id] = true;
            }
        }

        public static void CollectNeighbourCells(TiledGrid grid, List<int> edges, List<float> weights,
            int pixelX, int pixelY)
        {
            if (grid.GetCellDownNeighbourId(pixelX, pixelY, out int down)) { edges.Add(down); weights.Add(TiledGrid.CellDirectDist); }
            if (grid.GetCellUpNeighbourId(pixelX, pixelY, out int up)) { edges.Add(up); weights.Add(TiledGrid.CellDirectDist); }
            if (grid.GetCellLeftNeighbourId(pixelX, pixelY, out int left)) { edges.Add(left); weights.Add(TiledGrid.CellDirectDist); }
            if (grid.GetCellRightNeighbourId(pixelX, pixelY, out int right)) { edges.Add(right); weights.Add(TiledGrid.CellDirectDist); }
            if (grid.GetCellUpRightNeighbourId(pixelX, pixelY, out int upRight)) { edges.Add(upRight); weights.Add(TiledGrid.CellDiagonalDist); }
            if (grid.GetCellUpLeftNeighbourId(pixelX, pixelY, out int upLeft)) { edges.Add(upLeft); weights.Add(TiledGrid.CellDiagonalDist); }
            if (grid.GetCellDownLeftNeighbourId(pixelX, pixelY, out int downLeft)) { edges.Add(downLeft); weights.Add(TiledGrid.CellDiagonalDist); }
            if (grid.GetCellDownRightNeighbourId(pixelX, pixelY, out int downRight)) { edges.Add(downRight); weights.Add(TiledGrid.CellDiagonalDist); }
        }

        class DijkstraNode : FastPriorityQueueNode
        {
            public readonly int Id;

            public DijkstraNode(int id)
            {
                Id = id;
            }
        }
    }
}
