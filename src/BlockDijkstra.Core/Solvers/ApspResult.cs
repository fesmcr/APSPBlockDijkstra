using System;
using System.Collections.Generic;

namespace BlockDijkstra.Solvers
{
    /// <summary>
    /// All-pairs shortest path result over the grid's inner index space (n = InnerGridIds.Count).
    /// Dist[from * N + to] — path length in cell units (PositiveInfinity = unreachable).
    /// Next[from * N + to] — the node just before the end of the path between these two cells
    /// (walk a path backwards: to, Next[from,to], ... , from).
    /// </summary>
    public class ApspResult
    {
        public float[] Dist { get; }
        public int[] Next { get; }
        public int N { get; }

        public ApspResult(float[] dist, int[] next, int n)
        {
            Dist = dist;
            Next = next;
            N = n;
        }

        public float GetDistance(int from, int to) => Dist[from * N + to];

        /// <summary>
        /// Reconstructs the path as inner indices ordered from the end cell back to
        /// the start cell, both included. Empty when unreachable.
        /// </summary>
        public List<int> GetPath(int from, int to)
        {
            var path = new List<int>();

            if (from == to)
            {
                path.Add(from);
                return path;
            }

            if (float.IsInfinity(Dist[from * N + to]))
                return path;

            var current = to;
            var guard = 0;
            while (current != from)
            {
                if (current == -1 || guard++ > N)
                {
                    path.Clear();
                    return path;
                }

                path.Add(current);
                current = Next[from * N + current];
            }

            path.Add(from);
            return path;
        }

        /// <summary>
        /// All cells lying on any equal-length shortest path between two cells
        /// (the "diamond") — every v with d(from,v) + d(v,to) == d(from,to),
        /// endpoints included. Unordered (it's a 2D region, not a single route). Empty when
        /// unreachable. Uses only the distance matrix, so it is solver-independent.
        /// </summary>
        public List<int> GetAllShortestPathCells(int from, int to, float tieEpsilon = 1e-3f)
        {
            var cells = new List<int>();
            float total = Dist[from * N + to];
            if (float.IsInfinity(total)) return cells;

            for (int v = 0; v < N; v++)
            {
                float dfv = Dist[from * N + v];
                if (float.IsInfinity(dfv)) continue;
                float dvt = Dist[v * N + to];
                if (float.IsInfinity(dvt)) continue;

                if (Math.Abs(dfv + dvt - total) <= tieEpsilon)
                    cells.Add(v);
            }

            return cells;
        }
    }
}
