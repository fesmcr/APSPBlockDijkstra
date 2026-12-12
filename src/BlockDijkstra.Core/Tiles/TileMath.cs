using System;

namespace BlockDijkstra.Tiles
{
    /// <summary>
    /// Bit-level helpers for tile codes.
    ///
    /// Tile code bit order (must never change — the precomputed tables depend on it):
    /// a tile code is an int whose binary representation, MSB first over dim² bits, lists the
    /// tile cells by local id 0..dim²-1. Local id L maps to the pixel
    ///   (tileX*dim + L % dim,  tileY*dim + (dim-1 - L / dim)),
    /// i.e. local rows are enumerated from the top local row (highest pixel Y) downwards.
    /// Bit of local id L sits at position (dim²-1-L): it is the lowest bit of code >> (dim²-1-L).
    /// 1 = obstacle, 0 = free.
    /// </summary>
    public static class TileMath
    {
        public const float CellDirectDist = 1.0f;
        public const float CellDiagonalDist = 1.414f;

        /// <summary>Bit (0/1) of a local cell in a tile code.</summary>
        public static int BitAt(int code, int localId, int dimSqr)
            => (code >> (dimSqr - 1 - localId)) & 1;

        /// <summary>True if the local cell is an obstacle.</summary>
        public static bool IsObstacle(int code, int localId, int dimSqr)
            => BitAt(code, localId, dimSqr) == 1;

        /// <summary>The all-obstacle tile code for a dimension: all dim² bits set (511 / 65535 / 33554431).</summary>
        public static int FullObstacleCode(int dim) => (1 << (dim * dim)) - 1;

        /// <summary>
        /// Border code of a tile side: the dim bits of the given local ids, MSB first.
        /// </summary>
        public static int BorderCode(int code, int[] borderLocalIds, int dim, int dimSqr)
        {
            int b = 0;
            for (int i = 0; i < dim; i++)
            {
                b = (b << 1) | BitAt(code, borderLocalIds[i], dimSqr);
            }
            return b;
        }

        // Symmetry permutation tables ("mods"): mods[m][localId] = local id in the reduced
        // (canonical) tile that corresponds to localId in the actual tile under symmetry m.
        // m = 1..4 mirrors, 5..7 rotations; m = 0 means the tile is canonical itself.
        public static int[][] Mods(int dim)
        {
            var mods = new int[8][];
            if (dim == 3)
            {
                mods[1] = new int[9] { 0, 3, 6, 1, 4, 7, 2, 5, 8 };
                mods[2] = new int[9] { 2, 1, 0, 5, 4, 3, 8, 7, 6 };
                mods[3] = new int[9] { 8, 5, 2, 7, 4, 1, 6, 3, 0 };
                mods[4] = new int[9] { 6, 7, 8, 3, 4, 5, 0, 1, 2 };
                mods[5] = new int[9] { 6, 3, 0, 7, 4, 1, 8, 5, 2 };
                mods[6] = new int[9] { 8, 7, 6, 5, 4, 3, 2, 1, 0 };
                mods[7] = new int[9] { 2, 5, 8, 1, 4, 7, 0, 3, 6 };
            }
            else if (dim == 4)
            {
                mods[1] = new int[16] { 0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15 };
                mods[2] = new int[16] { 3, 2, 1, 0, 7, 6, 5, 4, 11, 10, 9, 8, 15, 14, 13, 12 };
                mods[3] = new int[16] { 15, 11, 7, 3, 14, 10, 6, 2, 13, 9, 5, 1, 12, 8, 4, 0 };
                mods[4] = new int[16] { 12, 13, 14, 15, 8, 9, 10, 11, 4, 5, 6, 7, 0, 1, 2, 3 };
                mods[5] = new int[16] { 12, 8, 4, 0, 13, 9, 5, 1, 14, 10, 6, 2, 15, 11, 7, 3 };
                mods[6] = new int[16] { 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0 };
                mods[7] = new int[16] { 3, 7, 11, 15, 2, 6, 10, 14, 1, 5, 9, 13, 0, 4, 8, 12 };
            }
            else if (dim == 5)
            {
                mods[1] = new int[25] { 0, 5, 10, 15, 20, 1, 6, 11, 16, 21, 2, 7, 12, 17, 22, 3, 8, 13, 18, 23, 4, 9, 14, 19, 24 };
                mods[2] = new int[25] { 4, 3, 2, 1, 0, 9, 8, 7, 6, 5, 14, 13, 12, 11, 10, 19, 18, 17, 16, 15, 24, 23, 22, 21, 20 };
                mods[3] = new int[25] { 24, 19, 14, 9, 4, 23, 18, 13, 8, 3, 22, 17, 12, 7, 2, 21, 16, 11, 6, 1, 20, 15, 10, 5, 0 };
                mods[4] = new int[25] { 20, 21, 22, 23, 24, 15, 16, 17, 18, 19, 10, 11, 12, 13, 14, 5, 6, 7, 8, 9, 0, 1, 2, 3, 4 };
                mods[5] = new int[25] { 20, 15, 10, 5, 0, 21, 16, 11, 6, 1, 22, 17, 12, 7, 2, 23, 18, 13, 8, 3, 24, 19, 14, 9, 4 };
                mods[6] = new int[25] { 24, 23, 22, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0 };
                mods[7] = new int[25] { 4, 9, 14, 19, 24, 3, 8, 13, 18, 23, 2, 7, 12, 17, 22, 1, 6, 11, 16, 21, 0, 5, 10, 15, 20 };
            }
            else
            {
                throw new ArgumentOutOfRangeException(nameof(dim), "Tile dimension must be 3, 4 or 5.");
            }

            return mods;
        }

        /// <summary>Inverse permutations: inv[m][ mods[m][i] ] = i.</summary>
        public static int[][] ModsInverse(int[][] mods)
        {
            var inv = new int[mods.Length][];
            for (int m = 0; m < mods.Length; m++)
            {
                if (mods[m] == null) continue;
                inv[m] = new int[mods[m].Length];
                for (int i = 0; i < mods[m].Length; i++)
                {
                    inv[m][mods[m][i]] = i;
                }
            }
            return inv;
        }

        //  3x3           4x4                    5x5
        //| 0 | 1 | 2 |   | 0  | 1  | 2  | 3  |   | 0  | 1  | 2  | 3  | 4  |
        //|---|---|---|   |----|----|----|----|   |----|----|----|----|----|
        //| 3 | 4 | 5 |   | 4  | 5  | 6  | 7  |   | 5  | 6  | 7  | 8  | 9  |
        //|---|---|---|   |----|----|----|----|   |----|----|----|----|----|
        //| 6 | 7 | 8 |   | 8  | 9  | 10 | 11 |   | 10 | 11 | 12 | 13 | 14 |
        //                |----|----|----|----|   |----|----|----|----|----|
        //                | 12 | 13 | 14 | 15 |   | 15 | 16 | 17 | 18 | 19 |
        //                                        |----|----|----|----|----|
        //                                        | 20 | 21 | 22 | 23 | 24 |

        // Ingress (border cell) local ids per tile side.
        public static int[] UpIngressIds(int dim)
        {
            if (dim == 3) return new[] { 0, 1, 2 };
            if (dim == 4) return new[] { 0, 1, 2, 3 };
            if (dim == 5) return new[] { 0, 1, 2, 3, 4 };
            throw new ArgumentOutOfRangeException(nameof(dim));
        }

        public static int[] RightIngressIds(int dim)
        {
            if (dim == 3) return new[] { 2, 5, 8 };
            if (dim == 4) return new[] { 3, 7, 11, 15 };
            if (dim == 5) return new[] { 4, 9, 14, 19, 24 };
            throw new ArgumentOutOfRangeException(nameof(dim));
        }

        public static int[] DownIngressIds(int dim)
        {
            if (dim == 3) return new[] { 6, 7, 8 };
            if (dim == 4) return new[] { 12, 13, 14, 15 };
            if (dim == 5) return new[] { 20, 21, 22, 23, 24 };
            throw new ArgumentOutOfRangeException(nameof(dim));
        }

        public static int[] LeftIngressIds(int dim)
        {
            if (dim == 3) return new[] { 0, 3, 6 };
            if (dim == 4) return new[] { 0, 4, 8, 12 };
            if (dim == 5) return new[] { 0, 5, 10, 15, 20 };
            throw new ArgumentOutOfRangeException(nameof(dim));
        }

        // Corner local ids, used by the diagonal tile-neighbour relaxation.
        public static int LeftUpCorner(int dim) => 0;
        public static int RightUpCorner(int dim) => dim - 1;
        public static int LeftDownCorner(int dim) => dim * (dim - 1);
        public static int RightDownCorner(int dim) => dim * dim - 1;

        /// <summary>
        /// Computes the local all-pairs Dist/Next matrices of a single tile configuration by
        /// Floyd–Warshall over its dim² cells (8-neighbour adjacency, 1 / 1.414 weights).
        /// This is how the generator builds the tables, and how 5x5 tiles are handled
        /// at runtime (their file-based tables are impractically large).
        /// </summary>
        public static void LocalFloydWarshall(int code, int dim, out float[] dist, out byte[] next)
        {
            int n = dim * dim;
            int matrixDim = n * n;
            dist = new float[matrixDim];
            next = new byte[matrixDim];

            for (int i = 0; i < matrixDim; i++)
            {
                dist[i] = float.PositiveInfinity;
                next[i] = (byte)(i / n);
            }

            for (int i = 0; i < n; i++)
            {
                if (IsObstacle(code, i, n)) continue;

                int xi = i % dim;
                int yi = i / dim;

                for (int j = 0; j < n; j++)
                {
                    if (IsObstacle(code, j, n)) continue;

                    if (i == j)
                    {
                        dist[i * n + j] = 0;
                        continue;
                    }

                    int xj = j % dim;
                    int yj = j / dim;

                    int difX = Math.Abs(xi - xj);
                    int difY = Math.Abs(yj - yi);

                    if ((difX == 1 && difY == 0) || (difX == 0 && difY == 1))
                    {
                        dist[i * n + j] = CellDirectDist;
                    }
                    else if (difX == 1 && difY == 1)
                    {
                        dist[i * n + j] = CellDiagonalDist;
                    }
                }
            }

            for (int k = 0; k < n; k++)
            {
                for (int i = 0; i < n; i++)
                {
                    for (int j = 0; j < n; j++)
                    {
                        if (i == j) continue;
                        if (dist[i * n + k] + dist[k * n + j] < dist[i * n + j])
                        {
                            dist[i * n + j] = dist[i * n + k] + dist[k * n + j];
                            next[i * n + j] = next[k * n + j];
                        }
                    }
                }
            }
        }
    }
}
