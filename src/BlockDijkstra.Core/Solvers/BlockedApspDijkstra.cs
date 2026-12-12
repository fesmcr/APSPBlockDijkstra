using System;
using System.Collections.Generic;
using System.Diagnostics;
using BlockDijkstra.Grid;
using BlockDijkstra.Tiles;
using Priority_Queue;

namespace BlockDijkstra.Solvers
{
    /// <summary>
    /// Blocked all-pairs shortest paths (Section 3 and Figure 9 of the paper): per start tile, a
    /// Dijkstra over tiles seeds the global matrices with the tile's precomputed local distances and
    /// relaxes across tile borders using precomputed border-combination tables. One run of the tile
    /// Dijkstra serves all cells of the start tile at once.
    ///
    /// For tile dim 3/4 the local tables come from the TileCatalog (stored for 3x3, computed
    /// at the first use for 4x4); for dim 5 they are computed on the fly per unique tile code
    /// (a floorplan uses a few hundred unique codes, so the multi-gigabyte 5x5 database is not
    /// needed).
    /// </summary>
    public class BlockedApspDijkstra
    {
        readonly TiledGrid _grid;
        readonly int _n;
        readonly int _dim;
        readonly int _dsq;
        readonly int _tilesN;
        readonly int _fullCode;
        readonly int _borderLn;

        readonly Dictionary<int, float[]> _tileDist = new Dictionary<int, float[]>();
        readonly Dictionary<int, byte[]> _tileNext = new Dictionary<int, byte[]>();
        int[] _tileInnerIds;        // tileId * dim² + local -> inner index or -1
        bool[] _tileCellObstacle;   // tileId * dim² + local -> Grid[cell] == 1
        int[] _tileBorderCodes;     // tileId * 4 + side -> dim-bit border code
        BorderPair[][] _borderCombos;
        HashSet<int> _disconnectedCodes;

        bool[] _visitedTiles;
        float[] _dist;
        int[] _next;

        readonly int _leftUpCorn;
        readonly int _leftDownCorn;
        readonly int _rightUpCorn;
        readonly int _rightDownCorn;

        const int SideUp = 0;
        const int SideDown = 1;
        const int SideLeft = 2;
        const int SideRight = 3;

        /// <summary>Table/border precompute duration of the last Run (not part of Table 2 of the paper).</summary>
        public double PrepareSeconds { get; private set; }
        /// <summary>Tile-Dijkstra duration of the last Run (the time reported in Table 2 of the paper).</summary>
        public double SolveSeconds { get; private set; }
        /// <summary>Number of disconnected tiles of the grid, as counted in Table 2 of the paper.</summary>
        public int DisconnectedTileCount { get; private set; }

        public BlockedApspDijkstra(TiledGrid grid)
        {
            _grid = grid;
            _n = grid.InnerGridIds.Count;
            _dim = grid.TileDim;
            _dsq = grid.TileDimSqr;
            _tilesN = grid.TileCodes.Length;
            _fullCode = TileMath.FullObstacleCode(_dim);
            _borderLn = 1 << _dim;

            _leftUpCorn = TileMath.LeftUpCorner(_dim);
            _leftDownCorn = TileMath.LeftDownCorner(_dim);
            _rightUpCorn = TileMath.RightUpCorner(_dim);
            _rightDownCorn = TileMath.RightDownCorner(_dim);
        }

        public static ApspResult Run(TiledGrid grid) => new BlockedApspDijkstra(grid).Run();

        public ApspResult Run()
        {
            var watch = Stopwatch.StartNew();

            _dist = new float[_n * _n];
            _next = new int[_n * _n];
            for (int i = 0; i < _dist.Length; i++)
            {
                _dist[i] = float.PositiveInfinity;
                _next[i] = i / _n;
            }

            BuildTileTables();
            PrecomputeBorderCombos();
            ComputeDisconnectedCodes();

            watch.Stop();
            PrepareSeconds = watch.Elapsed.TotalSeconds;

            watch = Stopwatch.StartNew();
            IterateTiles();
            watch.Stop();
            SolveSeconds = watch.Elapsed.TotalSeconds;

            return new ApspResult(_dist, _next, _n);
        }

        // ---- precompute --------------------------------------------------------------------

        void BuildTileTables()
        {
            _tileInnerIds = new int[_tilesN * _dsq];
            _tileCellObstacle = new bool[_tilesN * _dsq];
            _tileBorderCodes = new int[_tilesN * 4];

            TileCatalog catalog = _dim != 5 ? TileCatalog.Load(_dim) : null;

            for (int i = 0; i < _tilesN; i++)
            {
                int code = _grid.TileCodes[i];

                // codes repeat across the map — compute/load each unique code once
                if (!_tileDist.ContainsKey(code))
                {
                    if (_dim == 5)
                    {
                        TileMath.LocalFloydWarshall(code, _dim, out var dist, out var next);
                        _tileDist[code] = dist;
                        _tileNext[code] = next;
                    }
                    else
                    {
                        _tileDist[code] = catalog.GetTileDistMatrix(code);
                        _tileNext[code] = catalog.GetTileNextMatrix(code);
                    }
                }

                for (int local = 0; local < _dsq; local++)
                {
                    _grid.GetGlobalCoordByTileIdAndLocalId(i, local, out int gridId, out int innerIndex);
                    _tileInnerIds[i * _dsq + local] = innerIndex;
                    _tileCellObstacle[i * _dsq + local] = _grid.Grid[gridId] == 1;
                }

                _tileBorderCodes[i * 4 + SideUp] = TileMath.BorderCode(code, _grid.UpIngressIds, _dim, _dsq);
                _tileBorderCodes[i * 4 + SideDown] = TileMath.BorderCode(code, _grid.DownIngressIds, _dim, _dsq);
                _tileBorderCodes[i * 4 + SideLeft] = TileMath.BorderCode(code, _grid.LeftIngressIds, _dim, _dsq);
                _tileBorderCodes[i * 4 + SideRight] = TileMath.BorderCode(code, _grid.RightIngressIds, _dim, _dsq);
            }
        }

        /// <summary>
        /// For every pair of facing border codes (b1 = current tile side, b2 = neighbour side),
        /// which neighbour border cells each current border cell connects to and at what step cost.
        /// Bit k of a border code is border cell k of the side, MSB first (bit = 1 -> obstacle).
        /// </summary>
        void PrecomputeBorderCombos()
        {
            _borderCombos = new BorderPair[_borderLn * _borderLn][];

            float direct = TiledGrid.CellDirectDist;
            float diagonal = TiledGrid.CellDiagonalDist;
            int li = _dim - 1; // last index

            for (int i = 0; i < _borderLn; i++)
            {
                for (int j = 0; j < _borderLn; j++)
                {
                    var combo = new BorderPair[_dim];
                    bool any = false;

                    for (int l = 0; l < _dim; l++)
                    {
                        int b1l = (i >> (li - l)) & 1;

                        if (b1l == 1) continue;

                        int b2l = (j >> (li - l)) & 1;
                        int b2Prev = l > 0 ? (j >> (li - (l - 1))) & 1 : 1;
                        int b2Nxt = l < li ? (j >> (li - (l + 1))) & 1 : 1;

                        BorderPair pair = null;

                        if (l == 0)
                        {
                            if (b2l == 0 && b2Nxt == 0)
                                pair = new BorderPair(new[] { 0, 1 }, new[] { direct, diagonal });
                            else if (b2l == 1 && b2Nxt == 0)
                                pair = new BorderPair(new[] { 1 }, new[] { diagonal });
                            else if (b2l == 0 && b2Nxt == 1)
                                pair = new BorderPair(new[] { 0 }, new[] { direct });
                        }
                        else if (l == li)
                        {
                            if (b2Prev == 0 && b2l == 0)
                                pair = new BorderPair(new[] { li, li - 1 }, new[] { direct, diagonal });
                            else if (b2Prev == 1 && b2l == 0)
                                pair = new BorderPair(new[] { li }, new[] { direct });
                            else if (b2Prev == 0 && b2l == 1)
                                pair = new BorderPair(new[] { li - 1 }, new[] { diagonal });
                        }
                        else
                        {
                            if (b2Prev == 0 && b2l == 0 && b2Nxt == 0)
                                pair = new BorderPair(new[] { l - 1, l, l + 1 }, new[] { diagonal, direct, diagonal });
                            else if (b2Prev == 1 && b2l == 0 && b2Nxt == 0)
                                pair = new BorderPair(new[] { l, l + 1 }, new[] { direct, diagonal });
                            else if (b2Prev == 0 && b2l == 1 && b2Nxt == 0)
                                pair = new BorderPair(new[] { l - 1, l + 1 }, new[] { diagonal, diagonal });
                            else if (b2Prev == 0 && b2l == 0 && b2Nxt == 1)
                                pair = new BorderPair(new[] { l - 1, l }, new[] { diagonal, direct });
                            else if (b2Prev == 1 && b2l == 1 && b2Nxt == 0)
                                pair = new BorderPair(new[] { l + 1 }, new[] { diagonal });
                            else if (b2Prev == 1 && b2l == 0 && b2Nxt == 1)
                                pair = new BorderPair(new[] { l }, new[] { direct });
                            else if (b2Prev == 0 && b2l == 1 && b2Nxt == 1)
                                pair = new BorderPair(new[] { l - 1 }, new[] { diagonal });
                        }

                        if (pair != null)
                        {
                            combo[l] = pair;
                            any = true;
                        }
                    }

                    _borderCombos[i * _borderLn + j] = any ? combo : null;
                }
            }
        }

        /// <summary>
        /// A tile code is "disconnected" when some free cell cannot reach every other free cell
        /// inside the tile — such tiles may need to be re-opened during the tile Dijkstra.
        /// </summary>
        void ComputeDisconnectedCodes()
        {
            _disconnectedCodes = new HashSet<int>();

            foreach (var entry in _tileDist)
            {
                int code = entry.Key;
                var dist = entry.Value;

                for (int i = 0; i < _dsq; i++)
                {
                    if (TileMath.IsObstacle(code, i, _dsq)) continue;

                    float sum = 0;
                    for (int j = 0; j < _dsq; j++)
                    {
                        if (TileMath.IsObstacle(code, j, _dsq)) continue;
                        sum += dist[i * _dsq + j];
                    }

                    if (float.IsInfinity(sum))
                    {
                        _disconnectedCodes.Add(code);
                        break;
                    }
                }
            }

            DisconnectedTileCount = 0;
            foreach (int code in _grid.TileCodes)
            {
                if (_disconnectedCodes.Contains(code)) DisconnectedTileCount++;
            }
        }

        // ---- tile-level Dijkstra -------------------------------------------------------------

        void IterateTiles()
        {
            for (int i = 0; i < _tilesN; i++)
            {
                if (_grid.TileCodes[i] == _fullCode) continue;

                var openSet = new FastPriorityQueue<TileNode>(_tilesN);
                var openSetDict = new Dictionary<int, TileNode>();
                _visitedTiles = new bool[_tilesN];

                SeedTileDistances(i);

                var node = new TileNode(i);
                openSet.Enqueue(node, 0);
                openSetDict[i] = node;

                while (openSet.Count > 0)
                {
                    var currentTile = openSet.Dequeue();
                    if (_visitedTiles[currentTile.TileId]) continue;

                    Expand(openSet, openSetDict, i, currentTile);
                }
            }
        }

        /// <summary>Seeds the global matrices with the start tile's local Dist/Next (Figure 3b of the paper).</summary>
        void SeedTileDistances(int tileId)
        {
            var distTile = _tileDist[_grid.TileCodes[tileId]];
            var nextTile = _tileNext[_grid.TileCodes[tileId]];

            for (int ci = 0; ci < _dsq; ci++)
            {
                var innerCi = _tileInnerIds[tileId * _dsq + ci];
                if (innerCi == -1) continue;
                if (_grid.Grid[_grid.InnerGridIds[innerCi]] == 1) continue;

                for (int cj = ci; cj < _dsq; cj++)
                {
                    var innerCj = _tileInnerIds[tileId * _dsq + cj];
                    if (innerCj == -1) continue;
                    if (_grid.Grid[_grid.InnerGridIds[innerCj]] == 1) continue;

                    _dist[innerCi * _n + innerCj] = _dist[innerCj * _n + innerCi] = distTile[ci * _dsq + cj];

                    _next[innerCi * _n + innerCj] = _tileInnerIds[tileId * _dsq + nextTile[ci * _dsq + cj]];
                    _next[innerCj * _n + innerCi] = _tileInnerIds[tileId * _dsq + nextTile[cj * _dsq + ci]];
                }
            }
        }

        void Expand(FastPriorityQueue<TileNode> openSet, Dictionary<int, TileNode> openSetDict,
            int startTileId, TileNode currentTile)
        {
            _grid.GetTileCoordsById(currentTile.TileId, out int tileX, out int tileY);

            if (_grid.GetDownNeighbourId(tileX, tileY, out int downId))
                RelaxSideNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, downId, SideDown, SideUp, _grid.DownIngressIds, _grid.UpIngressIds);

            if (_grid.GetRightNeighbourId(tileX, tileY, out int rightId))
                RelaxSideNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, rightId, SideRight, SideLeft, _grid.RightIngressIds, _grid.LeftIngressIds);

            if (_grid.GetUpNeighbourId(tileX, tileY, out int upId))
                RelaxSideNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, upId, SideUp, SideDown, _grid.UpIngressIds, _grid.DownIngressIds);

            if (_grid.GetLeftNeighbourId(tileX, tileY, out int leftId))
                RelaxSideNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, leftId, SideLeft, SideRight, _grid.LeftIngressIds, _grid.RightIngressIds);

            if (_grid.GetDownRightNeighbourId(tileX, tileY, out int downRightId))
                RelaxDiagNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, downRightId, _rightDownCorn, _leftUpCorn);

            if (_grid.GetUpRightNeighbourId(tileX, tileY, out int upRightId))
                RelaxDiagNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, upRightId, _rightUpCorn, _leftDownCorn);

            if (_grid.GetUpLeftNeighbourId(tileX, tileY, out int upLeftId))
                RelaxDiagNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, upLeftId, _leftUpCorn, _rightDownCorn);

            if (_grid.GetDownLeftNeighbourId(tileX, tileY, out int downLeftId))
                RelaxDiagNeighbour(openSet, openSetDict, startTileId, currentTile.TileId, downLeftId, _leftDownCorn, _rightUpCorn);

            _visitedTiles[currentTile.TileId] = true;
        }

        /// <summary>Relaxes a side neighbour through the pair of facing border codes.</summary>
        void RelaxSideNeighbour(FastPriorityQueue<TileNode> openSet, Dictionary<int, TileNode> openSetDict,
            int startTileId, int curTileId, int neighbourTileId, int curSide, int neighbourSide,
            int[] cBorders, int[] nBorders)
        {
            if (_grid.TileCodes[neighbourTileId] == _fullCode) return;

            int b1 = _tileBorderCodes[curTileId * 4 + curSide];
            int b2 = _tileBorderCodes[neighbourTileId * 4 + neighbourSide];

            var borders = _borderCombos[b1 * _borderLn + b2];
            if (borders == null) return;

            RelaxAcrossBorder(startTileId, curTileId, neighbourTileId, borders, cBorders, nBorders,
                _tileDist[_grid.TileCodes[neighbourTileId]], _tileNext[_grid.TileCodes[neighbourTileId]],
                out float minDist, out bool isMinimized);

            AddOrUpdateQueue(openSet, openSetDict, neighbourTileId, minDist, isMinimized);
        }

        /// <summary>Relaxes a diagonal neighbour through the single pair of touching corner cells.</summary>
        void RelaxDiagNeighbour(FastPriorityQueue<TileNode> openSet, Dictionary<int, TileNode> openSetDict,
            int startTileId, int curTileId, int neighbourTileId, int cBorder, int nBorder)
        {
            if (_grid.TileCodes[neighbourTileId] == _fullCode) return;

            var valid = RelaxAcrossCorner(startTileId, curTileId, neighbourTileId, cBorder, nBorder,
                out float minDist, out bool isMinimized);

            if (valid)
            {
                AddOrUpdateQueue(openSet, openSetDict, neighbourTileId, minDist, isMinimized);
            }
        }

        /// <summary>
        /// For every free cell of the start tile: if stepping over the border improves the distance
        /// to a facing border cell of the neighbour, the improvement is propagated to all cells of
        /// the neighbour tile through its local distance matrix.
        /// </summary>
        void RelaxAcrossBorder(int startTileId, int curTileId, int neighbourTileId,
            BorderPair[] borders, int[] cBorders, int[] nBorders,
            float[] distNTile, byte[] nextNTile, out float minDist, out bool isMinimized)
        {
            minDist = float.MaxValue;
            isMinimized = false;

            for (int l = 0; l < borders.Length; l++)
            {
                var pair = borders[l];
                if (pair == null) continue;

                var borderCellLocC = cBorders[l];
                var neighbourCells = pair.NeighbourCells;
                var stepWeights = pair.StepWeights;

                var innerBorderCellId = _tileInnerIds[curTileId * _dsq + borderCellLocC];

                for (int bi = 0; bi < neighbourCells.Length; bi++)
                {
                    var locbi = nBorders[neighbourCells[bi]];
                    var innerNBorderCellId = _tileInnerIds[neighbourTileId * _dsq + locbi];

                    // for every valid start tile cell
                    for (int i = 0; i < _dsq; i++)
                    {
                        if (_tileCellObstacle[startTileId * _dsq + i]) continue;

                        var innerStartCellId = _tileInnerIds[startTileId * _dsq + i];
                        if (innerStartCellId == -1) continue;

                        var stCbD = _dist[innerStartCellId * _n + innerBorderCellId];
                        if (float.IsInfinity(stCbD)) continue;

                        var stNbD = stCbD + stepWeights[bi];
                        var stNbDOld = _dist[innerStartCellId * _n + innerNBorderCellId];

                        // if we can improve the facing border cell, propagate into the whole
                        // neighbour tile; otherwise skip
                        if (stNbD < stNbDOld)
                        {
                            _dist[innerStartCellId * _n + innerNBorderCellId] = stNbD;
                            _next[innerStartCellId * _n + innerNBorderCellId] = innerBorderCellId;

                            minDist = Math.Min(minDist, stNbD);
                            isMinimized = true;
                        }
                        else
                        {
                            continue;
                        }

                        for (int j = 0; j < _dsq; j++)
                        {
                            if (j == locbi) continue;
                            if (_tileCellObstacle[neighbourTileId * _dsq + j]) continue;

                            var innerNeighCellId = _tileInnerIds[neighbourTileId * _dsq + j];
                            if (innerNeighCellId == -1) continue;

                            var nbCbD = distNTile[locbi * _dsq + j];

                            var newSumD = stCbD + nbCbD + stepWeights[bi];
                            var oldSumD = _dist[innerStartCellId * _n + innerNeighCellId];

                            if (newSumD < oldSumD)
                            {
                                _dist[innerStartCellId * _n + innerNeighCellId] = newSumD;
                                var locNext = nextNTile[locbi * _dsq + j];
                                _next[innerStartCellId * _n + innerNeighCellId] = _tileInnerIds[neighbourTileId * _dsq + locNext];

                                isMinimized = true;
                            }
                        }
                    }
                }
            }
        }

        /// <summary>The same relaxation for a diagonal neighbour: one corner cell on each side.</summary>
        bool RelaxAcrossCorner(int startTileId, int curTileId, int neighbourTileId,
            int borderCellLocC, int borderCellLocN, out float minDist, out bool isMinimized)
        {
            minDist = float.MaxValue;
            isMinimized = false;

            var distNTile = _tileDist[_grid.TileCodes[neighbourTileId]];
            var nextNTile = _tileNext[_grid.TileCodes[neighbourTileId]];

            if (_tileCellObstacle[curTileId * _dsq + borderCellLocC]) return false;
            var innerBorderCellId = _tileInnerIds[curTileId * _dsq + borderCellLocC];
            if (innerBorderCellId == -1) return false;

            if (_tileCellObstacle[neighbourTileId * _dsq + borderCellLocN]) return false;
            var innerNBorderCellId = _tileInnerIds[neighbourTileId * _dsq + borderCellLocN];
            if (innerNBorderCellId == -1) return false;

            for (int i = 0; i < _dsq; i++)
            {
                if (_tileCellObstacle[startTileId * _dsq + i]) continue;
                var innerStartCellId = _tileInnerIds[startTileId * _dsq + i];
                if (innerStartCellId == -1) continue;

                var stCbD = _dist[innerStartCellId * _n + innerBorderCellId];
                if (float.IsInfinity(stCbD)) continue;

                var stNbD = stCbD + TiledGrid.CellDiagonalDist;
                var stNbDOld = _dist[innerStartCellId * _n + innerNBorderCellId];

                if (stNbD < stNbDOld)
                {
                    _dist[innerStartCellId * _n + innerNBorderCellId] = stNbD;
                    _next[innerStartCellId * _n + innerNBorderCellId] = innerBorderCellId;
                    minDist = Math.Min(minDist, stNbD);
                    isMinimized = true;
                }
                else
                {
                    continue;
                }

                for (int j = 0; j < _dsq; j++)
                {
                    if (j == borderCellLocN) continue;
                    if (_tileCellObstacle[neighbourTileId * _dsq + j]) continue;

                    var innerNeighCellId = _tileInnerIds[neighbourTileId * _dsq + j];
                    if (innerNeighCellId == -1) continue;

                    var nbCbD = distNTile[borderCellLocN * _dsq + j];

                    var newSumD = stCbD + nbCbD + TiledGrid.CellDiagonalDist;
                    var oldSumD = _dist[innerStartCellId * _n + innerNeighCellId];

                    if (newSumD < oldSumD)
                    {
                        _dist[innerStartCellId * _n + innerNeighCellId] = newSumD;
                        var locNext = nextNTile[borderCellLocN * _dsq + j];
                        _next[innerStartCellId * _n + innerNeighCellId] = _tileInnerIds[neighbourTileId * _dsq + locNext];

                        isMinimized = true;
                    }
                }
            }

            return true;
        }

        /// <summary>Puts a neighbour tile into the queue with the smallest distance reached on its
        /// border. Disconnected tiles may need re-opening after they were visited (Figure 3g of the
        /// paper), which is why a better bound un-visits the tile.</summary>
        void AddOrUpdateQueue(FastPriorityQueue<TileNode> openSet, Dictionary<int, TileNode> openSetDict,
            int neighbourId, float minDist, bool isMinimized)
        {
            if (openSetDict.TryGetValue(neighbourId, out var node))
            {
                if (isMinimized || node.Priority > minDist)
                {
                    var md = Math.Min(minDist, node.Priority);
                    if (openSet.Contains(node))
                    {
                        openSet.UpdatePriority(node, md);
                    }
                    else
                    {
                        openSet.Enqueue(node, md);
                        _visitedTiles[neighbourId] = false;
                    }
                }
            }
            else
            {
                node = new TileNode(neighbourId);
                openSet.Enqueue(node, minDist);
                openSetDict[neighbourId] = node;
            }
        }

        class BorderPair
        {
            public readonly int[] NeighbourCells;
            public readonly float[] StepWeights;

            public BorderPair(int[] neighbourCells, float[] stepWeights)
            {
                NeighbourCells = neighbourCells;
                StepWeights = stepWeights;
            }
        }

        class TileNode : FastPriorityQueueNode
        {
            public readonly int TileId;

            public TileNode(int tileId)
            {
                TileId = tileId;
            }
        }
    }
}
