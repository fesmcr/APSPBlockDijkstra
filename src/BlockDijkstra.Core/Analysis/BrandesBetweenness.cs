using System;
using System.Collections.Generic;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;
using Priority_Queue;

namespace BlockDijkstra.Analysis
{
    /// <summary>
    /// Canonical Brandes betweenness centrality (Brandes 2001) on the 8-neighbour grid, with σ path
    /// counting: all equal-length shortest paths share the contribution of a pair.
    /// Every ordered pair contributes 1, so on an undirected grid each unordered pair counts twice.
    /// </summary>
    public static class BrandesBetweenness
    {
        const float TieEpsilon = 1e-4f;

        /// <summary>
        /// Same canonical Brandes betweenness, but reusing a precomputed APSP result instead of
        /// re-running a Dijkstra per source: the σ counts and the shortest-path predecessor DAG are
        /// reconstructed from result.Dist (a cell u is a predecessor of v from source s iff
        /// d(s,u) + w(u,v) == d(s,v)). Works with either solver's result — only distances are used.
        /// </summary>
        public static float[] Compute(ApspResult result, TiledGrid grid)
        {
            int n = result.N;
            var dist = result.Dist;

            var bc = new float[n];

            var sigma = new double[n];
            var delta = new double[n];
            var preds = new List<int>[n];
            for (int i = 0; i < n; i++) preds[i] = new List<int>(4);

            var order = new int[n];   // reachable cells of the current source
            var key = new float[n];   // sort keys (distance, ascending)
            var edges = new List<int>(8);
            var weights = new List<float>(8);

            for (int s = 0; s < n; s++)
            {
                if (grid.Grid[grid.InnerGridIds[s]] == 1) continue;
                int sRow = s * n;

                // gather reachable free cells within the range, reset their state
                int cnt = 0;
                for (int j = 0; j < n; j++)
                {
                    float d = dist[sRow + j];
                    if (float.IsInfinity(d)) continue;
                    if (grid.Grid[grid.InnerGridIds[j]] == 1) continue;

                    order[cnt] = j;
                    key[cnt] = d;
                    cnt++;
                    sigma[j] = 0;
                    delta[j] = 0;
                    preds[j].Clear();
                }

                // ascending distance => every predecessor is processed before its successor
                Array.Sort(key, order, 0, cnt);
                sigma[s] = 1;

                // build the shortest-path DAG + σ straight from the distance matrix
                for (int oi = 0; oi < cnt; oi++)
                {
                    int v = order[oi];
                    float dv = dist[sRow + v];

                    edges.Clear();
                    weights.Clear();
                    grid.GetPixelCoordByGridId(grid.InnerGridIds[v], out int px, out int py);
                    ClassicApspDijkstra.CollectNeighbourCells(grid, edges, weights, px, py);

                    for (int e = 0; e < edges.Count; e++)
                    {
                        int u = grid.InnerIndexByGridId[edges[e]];
                        if (u == -1) continue;

                        float du = dist[sRow + u];
                        if (float.IsInfinity(du)) continue;

                        if (Math.Abs(du + weights[e] - dv) <= TieEpsilon)
                        {
                            preds[v].Add(u);
                            sigma[v] += sigma[u];
                        }
                    }
                }

                // dependency accumulation, farthest cell first
                for (int oi = cnt - 1; oi >= 0; oi--)
                {
                    int w = order[oi];
                    var pw = preds[w];
                    for (int p = 0; p < pw.Count; p++)
                    {
                        int u = pw[p];
                        delta[u] += sigma[u] / sigma[w] * (1 + delta[w]);
                    }

                    if (w != s)
                        bc[w] += (float)delta[w];
                }
            }

            return bc;
        }

        public static float[] Compute(TiledGrid grid)
        {
            int n = grid.InnerGridIds.Count;

            var bc = new float[n];

            var dist = new float[n];
            var sigma = new double[n];
            var delta = new double[n];
            var preds = new List<int>[n];
            for (int i = 0; i < n; i++) preds[i] = new List<int>(4);

            var stack = new List<int>(n);
            var edges = new List<int>(8);
            var weights = new List<float>(8);

            for (int source = 0; source < n; source++)
            {
                if (grid.Grid[grid.InnerGridIds[source]] == 1) continue;

                for (int i = 0; i < n; i++)
                {
                    dist[i] = float.PositiveInfinity;
                    sigma[i] = 0;
                    delta[i] = 0;
                    preds[i].Clear();
                }
                stack.Clear();

                var visited = new System.Collections.BitArray(n);
                var heap = new FastPriorityQueue<Node>(n * 8 + 1);

                dist[source] = 0;
                sigma[source] = 1;
                heap.Enqueue(new Node(source), 0);

                while (heap.Count > 0)
                {
                    var current = heap.Dequeue();
                    int u = current.Id;
                    if (visited[u]) continue;
                    visited[u] = true;

                    stack.Add(u);

                    edges.Clear();
                    weights.Clear();
                    grid.GetPixelCoordByGridId(grid.InnerGridIds[u], out int px, out int py);
                    ClassicApspDijkstra.CollectNeighbourCells(grid, edges, weights, px, py);

                    for (int i = 0; i < edges.Count; i++)
                    {
                        int v = grid.InnerIndexByGridId[edges[i]];
                        if (v == -1 || visited[v]) continue;

                        float alt = dist[u] + weights[i];

                        if (alt < dist[v] - TieEpsilon)
                        {
                            dist[v] = alt;
                            sigma[v] = sigma[u];
                            preds[v].Clear();
                            preds[v].Add(u);
                            heap.Enqueue(new Node(v), alt);
                        }
                        else if (Math.Abs(alt - dist[v]) <= TieEpsilon)
                        {
                            sigma[v] += sigma[u];
                            preds[v].Add(u);
                        }
                    }
                }

                // accumulation: settle order is non-decreasing by distance, walk it backwards
                for (int s = stack.Count - 1; s >= 0; s--)
                {
                    int w = stack[s];
                    var pw = preds[w];
                    for (int p = 0; p < pw.Count; p++)
                    {
                        int v = pw[p];
                        delta[v] += sigma[v] / sigma[w] * (1 + delta[w]);
                    }

                    if (w != source)
                        bc[w] += (float)delta[w];
                }
            }

            return bc;
        }

        class Node : FastPriorityQueueNode
        {
            public readonly int Id;

            public Node(int id)
            {
                Id = id;
            }
        }
    }
}
