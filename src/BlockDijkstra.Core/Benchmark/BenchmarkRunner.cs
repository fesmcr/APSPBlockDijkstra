using System;
using System.Diagnostics;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Benchmark
{
    public class BenchmarkReport
    {
        public double[] ClassicSeconds;
        /// <summary>Tile-Dijkstra only (the time reported in Table 2 of the paper).</summary>
        public double[] BlockedSolveSeconds;
        /// <summary>Including the per-grid preparation of tile tables and border combinations.</summary>
        public double[] BlockedTotalSeconds;
        public bool DistancesEqual;
        public float MaxAbsDiff;
        public int N;
        /// <summary>Tiles whose free cells are split inside the tile; they slow the blocked solver down.</summary>
        public int DisconnectedTiles;
    }

    /// <summary>
    /// Times both solvers on the same grid and verifies their distance matrices agree. Both run on
    /// one thread by default, as in the paper.
    /// </summary>
    public static class BenchmarkRunner
    {
        public const float DistanceTolerance = 1e-3f;

        public static BenchmarkReport Run(TiledGrid grid, int repeats = 3, bool parallelClassic = false)
        {
            if (repeats < 1) repeats = 1;

            var report = new BenchmarkReport
            {
                ClassicSeconds = new double[repeats],
                BlockedSolveSeconds = new double[repeats],
                BlockedTotalSeconds = new double[repeats],
                N = grid.InnerGridIds.Count,
            };

            ApspResult classic = null;
            ApspResult blocked = null;

            for (int r = 0; r < repeats; r++)
            {
                var watch = Stopwatch.StartNew();
                classic = ClassicApspDijkstra.Run(grid, parallelClassic);
                watch.Stop();
                report.ClassicSeconds[r] = watch.Elapsed.TotalSeconds;

                var solver = new BlockedApspDijkstra(grid);
                blocked = solver.Run();
                report.BlockedSolveSeconds[r] = solver.SolveSeconds;
                report.BlockedTotalSeconds[r] = solver.PrepareSeconds + solver.SolveSeconds;
                report.DisconnectedTiles = solver.DisconnectedTileCount;
            }

            report.MaxAbsDiff = MaxAbsDistDiff(classic, blocked);
            report.DistancesEqual = report.MaxAbsDiff < DistanceTolerance;

            return report;
        }

        /// <summary>Max |classic - blocked| over all pairs; matching infinities count as equal.</summary>
        public static float MaxAbsDistDiff(ApspResult a, ApspResult b)
        {
            if (a.N != b.N) throw new ArgumentException("Results have different dimensions.");

            float max = 0;
            for (int i = 0; i < a.Dist.Length; i++)
            {
                var da = a.Dist[i];
                var db = b.Dist[i];

                if (float.IsInfinity(da) && float.IsInfinity(db)) continue;

                var diff = Math.Abs(da - db);
                if (diff > max) max = diff;
            }

            return max;
        }
    }
}
