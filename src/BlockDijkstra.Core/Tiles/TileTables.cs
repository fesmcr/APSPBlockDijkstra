using System;
using System.Collections.Generic;

namespace BlockDijkstra.Tiles
{
    /// <summary>
    /// The tables of the Local Distance Database for one tile dimension, and their generator.
    /// The generator enumerates all tile configurations, reduces them by the 8 symmetries of the
    /// square, and computes the local Dist/Next matrices of every canonical tile by Floyd–Warshall.
    ///
    /// 3x3 -> 102 canonical tiles, 4x4 -> 8548, 5x5 -> 4,211,744.
    /// </summary>
    public sealed class TileTables
    {
        /// <summary>code -> index into the reduced (canonical) tile list.</summary>
        public int[] ToReducedIds;
        /// <summary>code -> symmetry mod (0 when the code is canonical itself).</summary>
        public int[] Mods;
        /// <summary>reduced index -> canonical tile code.</summary>
        public int[] Reduced;
        /// <summary>reduced index -> dim²×dim² distance matrix. Empty when generated without matrices.</summary>
        public float[] Dist;
        /// <summary>reduced index -> dim²×dim² next-hop matrix. Empty when generated without matrices.</summary>
        public byte[] Next;

        /// <summary>
        /// Computes the tables from scratch. Without matrices only the reduction is computed
        /// (the 5x5 matrices would take several gigabytes). The progress callback, if given,
        /// receives the number of codes done and the number of canonical tiles found so far.
        /// </summary>
        public static TileTables Generate(int dim, bool withMatrices = true, Action<int, int> progress = null)
        {
            int dimSqr = dim * dim;
            int total = 1 << dimSqr;

            var mods = TileMath.Mods(dim);

            var toReduced = new int[total];
            var modList = new int[total];
            var reduced = new List<int>();
            var reducedIndexByCode = new Dictionary<int, int>();
            var dist = new List<float>();
            var next = new List<byte>();

            for (int code = 0; code < total; code++)
            {
                // canonical = the orbit minimum (the first orbit element the ascending enumeration
                // met); mod = the smallest m with permute(canonical, mods[m]) == code
                int canonical = code;
                for (int m = 1; m <= 7; m++)
                {
                    int image = Permute(code, mods[m], dimSqr);
                    if (image < canonical) canonical = image;
                }

                int refMod = -1;
                if (canonical != code)
                {
                    for (int m = 1; m <= 7; m++)
                    {
                        if (Permute(canonical, mods[m], dimSqr) == code)
                        {
                            refMod = m;
                            break;
                        }
                    }
                }

                if (canonical == code)
                {
                    toReduced[code] = reduced.Count;
                    modList[code] = 0;
                    reducedIndexByCode[code] = reduced.Count;
                    reduced.Add(code);

                    if (withMatrices)
                    {
                        TileMath.LocalFloydWarshall(code, dim, out var tileDist, out var tileNext);
                        dist.AddRange(tileDist);
                        next.AddRange(tileNext);
                    }
                }
                else
                {
                    toReduced[code] = reducedIndexByCode[canonical];
                    modList[code] = refMod;
                }

                if (progress != null && code % 100000 == 0 && code > 0)
                    progress(code, reduced.Count);
            }

            return new TileTables
            {
                ToReducedIds = toReduced,
                Mods = modList,
                Reduced = reduced.ToArray(),
                Dist = dist.ToArray(),
                Next = next.ToArray(),
            };
        }

        /// <summary>image[k] = tile bit at perm[k].</summary>
        static int Permute(int code, int[] perm, int dimSqr)
        {
            int result = 0;
            for (int k = 0; k < dimSqr; k++)
            {
                result = (result << 1) | TileMath.BitAt(code, perm[k], dimSqr);
            }
            return result;
        }
    }
}
