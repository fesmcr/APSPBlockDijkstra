using System;
using System.IO;
using System.Linq;
using BlockDijkstra.Tiles;

namespace BlockDijkstra.TileGen
{
    /// <summary>
    /// Writes the tile shortest-path tables (the Local Distance Database of the paper) to files.
    /// The tables are computed by TileTables.Generate of the library: for a tile dimension it
    /// enumerates all tile configurations, reduces them by the 8 square symmetries, and computes
    /// the local Dist/Next matrices of every canonical tile by Floyd–Warshall.
    ///
    /// Output files (per dim NxN, all in the int32-count binary format of TileResources):
    ///   tiles_NxN         code -> reduced index
    ///   tiles_mod_NxN     code -> symmetry mod (0 = canonical)
    ///   tiles_reduced_NxN reduced index -> canonical code
    ///   tiles_dist_NxN    reduced index -> dim²×dim² float distance matrix
    ///   tiles_next_NxN    reduced index -> dim²×dim² byte next-hop matrix
    ///
    /// 3x3 -> 102 canonical tiles, 4x4 -> 8548, 5x5 -> 4,211,744 (5x5 dist/next are not generated:
    /// the runtime computes 5x5 tiles on the fly and the full tables would be several gigabytes).
    ///
    /// Only the 3x3 tables are stored in the repository. The library computes the 4x4 tables
    /// itself when they are first needed.
    /// </summary>
    class Program
    {
        static int Main(string[] args)
        {
            if (args.Length == 0)
            {
                Console.WriteLine("usage: tilegen <3|4|5> [--out <dir>]   generate tables");
                Console.WriteLine("       tilegen verify 3                generate and compare with the stored 3x3 tables");
                return 1;
            }

            bool verify = args[0] == "verify";
            var dimArg = verify ? (args.Length > 1 ? args[1] : null) : args[0];

            if (dimArg == null || !int.TryParse(dimArg, out int dim) || dim < 3 || dim > 5)
            {
                Console.Error.WriteLine("Tile dimension must be 3, 4 or 5.");
                return 1;
            }

            if (verify && dim != 3)
            {
                Console.Error.WriteLine("verify supports 3 only (only the 3x3 tables are stored).");
                return 1;
            }

            int total = 1 << (dim * dim);
            Console.WriteLine($"Generating {dim}x{dim} tiles ({total} configurations)...");

            var tables = TileTables.Generate(dim, withMatrices: dim != 5,
                progress: (done, canonical) => Console.WriteLine($"  {done}/{total}, {canonical} canonical so far"));

            Console.WriteLine($"Done: {tables.Reduced.Length} canonical tiles.");

            if (verify)
                return Verify(tables) ? 0 : 2;

            string outDir = ".";
            var outIndex = Array.IndexOf(args, "--out");
            if (outIndex >= 0 && outIndex + 1 < args.Length) outDir = args[outIndex + 1];
            Directory.CreateDirectory(outDir);

            WriteTables(dim, outDir, tables);
            return 0;
        }

        static void WriteTables(int dim, string outDir, TileTables t)
        {
            string suffix = $"{dim}x{dim}";

            using (var s = File.Create(Path.Combine(outDir, $"tiles_{suffix}")))
                TileResources.WriteIntArray(s, t.ToReducedIds);
            using (var s = File.Create(Path.Combine(outDir, $"tiles_mod_{suffix}")))
                TileResources.WriteIntArray(s, t.Mods);
            using (var s = File.Create(Path.Combine(outDir, $"tiles_reduced_{suffix}")))
                TileResources.WriteIntArray(s, t.Reduced);

            if (dim != 5)
            {
                using (var s = File.Create(Path.Combine(outDir, $"tiles_dist_{suffix}")))
                    TileResources.WriteFloatArray(s, t.Dist);
                using (var s = File.Create(Path.Combine(outDir, $"tiles_next_{suffix}")))
                    TileResources.WriteByteArray(s, t.Next);
            }

            Console.WriteLine($"Tables written to {Path.GetFullPath(outDir)}.");
        }

        /// <summary>
        /// Compares the generated 3x3 tables with the stored ones. The reduction
        /// (toReduced/mod/reduced) must match exactly; the distances of every code are compared
        /// with a fresh Floyd–Warshall run on that code.
        /// </summary>
        static bool Verify(TileTables generated)
        {
            const int dim = 3;
            var catalog = TileCatalog.Load(dim);
            int dimSqr = dim * dim;
            bool ok = true;

            if (!generated.Reduced.SequenceEqual(catalog.Reduced))
            {
                Console.Error.WriteLine("MISMATCH: reduced tile list differs from the stored one.");
                ok = false;
            }

            if (!generated.ToReducedIds.SequenceEqual(catalog.ToReducedIds))
            {
                Console.Error.WriteLine("MISMATCH: code->reduced mapping differs from the stored one.");
                ok = false;
            }

            if (!generated.Mods.SequenceEqual(catalog.Mod))
            {
                Console.Error.WriteLine("MISMATCH: mod table differs from the stored one.");
                ok = false;
            }

            // distances: free-to-free entries must be equal for every code
            int total = 1 << dimSqr;

            for (int code = 0; code < total; code++)
            {
                var stored = catalog.GetTileDistMatrix(code);
                TileMath.LocalFloydWarshall(code, dim, out var fw, out _);

                for (int i = 0; i < dimSqr * dimSqr; i++)
                {
                    int from = i / dimSqr, to = i % dimSqr;
                    if (TileMath.IsObstacle(code, from, dimSqr) || TileMath.IsObstacle(code, to, dimSqr)) continue;
                    if (float.IsInfinity(stored[i]) && float.IsInfinity(fw[i])) continue;

                    if (Math.Abs(stored[i] - fw[i]) > 1e-4)
                    {
                        Console.Error.WriteLine($"MISMATCH: code {code} dist[{from},{to}] stored={stored[i]} generated={fw[i]}");
                        ok = false;
                    }
                }
            }

            Console.WriteLine(ok ? "Verification PASSED." : "Verification FAILED.");
            return ok;
        }
    }
}
