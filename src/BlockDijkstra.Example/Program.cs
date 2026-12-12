using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using BlockDijkstra.Analysis;
using BlockDijkstra.Benchmark;
using BlockDijkstra.Geometry;
using BlockDijkstra.Grid;
using BlockDijkstra.Solvers;

namespace BlockDijkstra.Example
{
    /// <summary>
    /// Runs the classical and the blocked APSP Dijkstra on a small floor plan for the block sizes
    /// 3x3, 4x4 and 5x5, checks that both give the same distances, and prints the times: the best
    /// of several runs of each. The classical solver does the same work for every block size, so
    /// it gets one time, the best of all its runs.
    /// The floor plan and the cell size are set at the top of this file.
    /// </summary>
    class Program
    {
        // metres
        const double Width = 30;
        const double Height = 18;
        const double CellSize = 0.4;
        const int Repeats = 7;

        static void Main()
        {
            CultureInfo.CurrentCulture = CultureInfo.InvariantCulture;

            var walls = FloorPlan();
            var seed = new Point2d(1, 1);   // any point inside the walkable area

            Console.WriteLine($"Floor plan {Width} x {Height} m, cell {CellSize} m, {walls.Count} wall segments; the best of {Repeats} runs of each solver");
            Console.WriteLine();
            Console.WriteLine("block   cells   blocks   disconnected   classical (s)   blocked (s)   blocked + tables (s)   speed-up   distances equal");

            var tileDims = new[] { 3, 4, 5 };
            var grids = tileDims.Select(tileDim => new TiledGrid(walls, null, seed, CellSize, tileDim)).ToArray();
            var reports = grids.Select(grid => BenchmarkRunner.Run(grid, Repeats)).ToArray();

            // the free cells are the same for every block size, and so is the work of the classical solver
            double classic = reports.Min(report => report.ClassicSeconds.Min());

            for (int i = 0; i < tileDims.Length; i++)
            {
                var report = reports[i];
                double blocked = report.BlockedSolveSeconds.Min();
                double blockedTotal = report.BlockedTotalSeconds.Min();

                Console.WriteLine(
                    $"{tileDims[i]}x{tileDims[i]}   {report.N,7}  {grids[i].TileCodes.Length,7}  {report.DisconnectedTiles,13}  {classic,14:F3}  {blocked,12:F3}  {blockedTotal,21:F3}  " +
                    $"{classic / blocked,8:F1}x   {(report.DistancesEqual ? "yes" : "NO")} (max diff {report.MaxAbsDiff:G3})");
            }

            // Centralities on the 3x3 grid. Closeness needs distances only, so it is the same for
            // both solvers. Path-based betweenness follows the geometry of the stored paths, and
            // this geometry is different for the two solvers.
            var grid3 = new TiledGrid(walls, null, seed, CellSize, 3);
            var classicResult = ClassicApspDijkstra.Run(grid3);
            var blockedResult = BlockedApspDijkstra.Run(grid3);

            var closenessClassic = Closeness.Compute(classicResult, grid3);
            var closenessBlocked = Closeness.Compute(blockedResult, grid3);
            var betweennessClassic = NextPathBetweenness.Compute(classicResult, grid3);
            var betweennessBlocked = NextPathBetweenness.Compute(blockedResult, grid3);

            Console.WriteLine();
            Console.WriteLine($"Closeness, largest relative difference between the solvers:  {MaxRelativeDiff(closenessClassic, closenessBlocked):P4}");
            Console.WriteLine($"Betweenness, correlation between the solvers:                {Correlation(betweennessClassic, betweennessBlocked):F4}");
        }

        /// <summary>An outer wall, three rooms with doors along a corridor, and two free-standing walls.</summary>
        static List<Segment2d> FloorPlan()
        {
            var walls = new List<Segment2d>
            {
                // outer wall
                new Segment2d(0, 0, Width, 0),
                new Segment2d(Width, 0, Width, Height),
                new Segment2d(Width, Height, 0, Height),
                new Segment2d(0, Height, 0, 0),

                // corridor wall with three doors
                new Segment2d(0, 11, 4, 11),
                new Segment2d(6, 11, 14, 11),
                new Segment2d(16, 11, 24, 11),
                new Segment2d(26, 11, Width, 11),

                // walls between the rooms
                new Segment2d(10, 11, 10, Height),
                new Segment2d(20, 11, 20, Height),

                // free-standing walls in the hall
                new Segment2d(8, 3, 8, 8),
                new Segment2d(15, 5, 23, 5),
            };

            return walls;
        }

        static double MaxRelativeDiff(float[] a, float[] b)
        {
            double max = 0;
            for (int i = 0; i < a.Length; i++)
            {
                if (a[i] == 0 && b[i] == 0) continue;
                max = Math.Max(max, Math.Abs(a[i] - b[i]) / Math.Max(Math.Abs(a[i]), Math.Abs(b[i])));
            }
            return max;
        }

        static double Correlation(float[] a, float[] b)
        {
            double meanA = a.Average(v => (double)v);
            double meanB = b.Average(v => (double)v);
            double cov = 0, varA = 0, varB = 0;

            for (int i = 0; i < a.Length; i++)
            {
                double da = a[i] - meanA, db = b[i] - meanB;
                cov += da * db;
                varA += da * da;
                varB += db * db;
            }

            return cov / Math.Sqrt(varA * varB);
        }
    }
}
