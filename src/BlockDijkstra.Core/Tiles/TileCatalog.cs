using System;
using System.Collections.Concurrent;

namespace BlockDijkstra.Tiles
{
    /// <summary>
    /// The Local Distance Database (LDDB) of the paper: precomputed per-tile-configuration shortest
    /// path tables for a tile dimension (3 or 4), built once and cached process-wide. The 3x3
    /// tables are stored in this assembly; the 4x4 tables are computed when they are first needed
    /// (TileTables.Generate, a fraction of a second).
    ///
    /// For each canonical ("reduced") tile the tables store the full dim²×dim² local Dist/Next
    /// matrices; every other tile maps to a canonical one via a symmetry permutation
    /// (TileMath.Mods). 5x5 has no catalog — its local matrices are computed on the
    /// fly per encountered code (see TileMath.LocalFloydWarshall), because the full 5x5
    /// database takes several gigabytes (Table 1 of the paper).
    /// </summary>
    public sealed class TileCatalog
    {
        static readonly ConcurrentDictionary<int, TileCatalog> Cache = new ConcurrentDictionary<int, TileCatalog>();

        public int TileDim { get; }
        public int TileDimSqr { get; }

        /// <summary>code -> index into the reduced (canonical) tile list.</summary>
        public int[] ToReducedIds { get; }
        /// <summary>code -> symmetry mod (0 when the code is canonical itself).</summary>
        public int[] Mod { get; }
        /// <summary>reduced index -> canonical tile code.</summary>
        public int[] Reduced { get; }

        readonly float[] _dist;   // reduced index * dim²*dim² blocks
        readonly byte[] _next;
        readonly int[][] _mods;
        readonly int[][] _modsInverse;

        TileCatalog(int tileDim)
        {
            if (tileDim != 3 && tileDim != 4)
                throw new ArgumentOutOfRangeException(nameof(tileDim),
                    "TileCatalog only exists for 3x3 and 4x4; 5x5 tiles are computed on the fly.");

            TileDim = tileDim;
            TileDimSqr = tileDim * tileDim;

            if (tileDim == 3)
            {
                ToReducedIds = TileResources.ReadIntArray(TileResources.OpenEmbedded("tiles_3x3"));
                Mod = TileResources.ReadIntArray(TileResources.OpenEmbedded("tiles_mod_3x3"));
                Reduced = TileResources.ReadIntArray(TileResources.OpenEmbedded("tiles_reduced_3x3"));
                _dist = TileResources.ReadFloatArray(TileResources.OpenEmbedded("tiles_dist_3x3"));
                _next = TileResources.ReadByteArray(TileResources.OpenEmbedded("tiles_next_3x3"));
            }
            else
            {
                var tables = TileTables.Generate(tileDim);
                ToReducedIds = tables.ToReducedIds;
                Mod = tables.Mods;
                Reduced = tables.Reduced;
                _dist = tables.Dist;
                _next = tables.Next;
            }

            _mods = TileMath.Mods(tileDim);
            _modsInverse = TileMath.ModsInverse(_mods);
        }

        public static TileCatalog Load(int tileDim) => Cache.GetOrAdd(tileDim, d => new TileCatalog(d));

        public int ReducedCount => Reduced.Length;

        /// <summary>Local dim²×dim² distance matrix for a tile code.</summary>
        public float[] GetTileDistMatrix(int code)
        {
            int reducedIndex = ToReducedIds[code];
            int mod = Mod[code];
            int dsq = TileDimSqr;
            var result = new float[dsq * dsq];

            for (int i = 0; i < dsq; i++)
            {
                for (int j = i; j < dsq; j++)
                {
                    result[i * dsq + j] = result[j * dsq + i] = mod == 0
                        ? _dist[reducedIndex * dsq * dsq + i * dsq + j]
                        : _dist[reducedIndex * dsq * dsq + _mods[mod][i] * dsq + _mods[mod][j]];
                }
            }

            return result;
        }

        /// <summary>Local dim²×dim² next-hop matrix for a tile code (values are local ids).</summary>
        public byte[] GetTileNextMatrix(int code)
        {
            int reducedIndex = ToReducedIds[code];
            int mod = Mod[code];
            int dsq = TileDimSqr;
            var result = new byte[dsq * dsq];

            if (mod == 0)
            {
                for (int i = 0; i < dsq; i++)
                {
                    for (int j = 0; j < dsq; j++)
                    {
                        result[i * dsq + j] = _next[reducedIndex * dsq * dsq + i * dsq + j];
                    }
                }
            }
            else
            {
                var inv = _modsInverse[mod];
                for (int i = 0; i < dsq; i++)
                {
                    for (int j = 0; j < dsq; j++)
                    {
                        var reducedNext = _next[reducedIndex * dsq * dsq + _mods[mod][i] * dsq + _mods[mod][j]];
                        result[i * dsq + j] = (byte)inv[reducedNext];
                    }
                }
            }

            return result;
        }
    }
}
