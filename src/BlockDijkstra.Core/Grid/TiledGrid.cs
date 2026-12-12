using System;
using System.Collections.Generic;
using BlockDijkstra.Geometry;
using BlockDijkstra.Tiles;

namespace BlockDijkstra.Grid
{
    /// <summary>
    /// An 8-neighbour grid rasterized from obstacle segments, partitioned into TileDim×TileDim tiles
    /// (the "blocks" of the paper). Every tile is described by one integer code.
    ///
    /// Cell encoding after construction: Grid[id] == 0 free, == 1 blocked.
    /// InnerGridIds lists the cells that were free after the pass of the static obstacles; a cell
    /// that a dynamic obstacle covers or cuts off later stays in the list with Grid[id] == 1 and is
    /// skipped by the solvers. All solver matrices are indexed by the position in InnerGridIds.
    /// </summary>
    public class TiledGrid
    {
        public const float CellDirectDist = TileMath.CellDirectDist;
        public const float CellDiagonalDist = TileMath.CellDiagonalDist;

        public double CellSize { get; }
        public int TileDim { get; }
        public int TileDimSqr { get; }

        public int PixelWidth { get; private set; }
        public int PixelHeight { get; private set; }
        public int TilesWidth { get; private set; }
        public int TilesHeight { get; private set; }

        public Point2d BBMinPoint { get; private set; }
        public Point2d BBMaxPoint { get; private set; }

        public IReadOnlyList<Segment2d> StaticObstacles { get; }
        public IReadOnlyList<Segment2d> DynamicObstacles { get; }
        public Point2d FillPoint { get; }

        /// <summary>0 = free, 1 = blocked.</summary>
        public byte[] Grid;
        /// <summary>true = blocked (same info as Grid, kept for cheap checks).</summary>
        public bool[] GridBool;

        /// <summary>Cells free after the static pass (see class remarks). Solver index space.</summary>
        public List<int> InnerGridIds { get; private set; }
        /// <summary>gridId -> index in InnerGridIds, or -1. Replaces InnerGridIds.IndexOf.</summary>
        public int[] InnerIndexByGridId { get; private set; }
        /// <summary>World-space centers of InnerGridIds cells (same order).</summary>
        public List<Point2d> InnerGridPoints { get; private set; }

        /// <summary>Tile codes, row-major by tile (see TileMath for the bit order).</summary>
        public int[] TileCodes { get; private set; }
        /// <summary>World-space origin (min corner) of each tile.</summary>
        public List<Point2d> TileOriginPoints { get; private set; }

        public int[] UpIngressIds { get; }
        public int[] DownIngressIds { get; }
        public int[] LeftIngressIds { get; }
        public int[] RightIngressIds { get; }

        public TiledGrid(IReadOnlyList<Segment2d> staticObstacles, IReadOnlyList<Segment2d> dynamicObstacles,
            Point2d fillPoint, double cellSize, int tileDim)
        {
            if (staticObstacles == null || staticObstacles.Count == 0)
                throw new ArgumentException("At least one static obstacle segment is required (it defines the bounding box).", nameof(staticObstacles));
            if (tileDim != 3 && tileDim != 4 && tileDim != 5)
                throw new ArgumentOutOfRangeException(nameof(tileDim), "Tile dimension must be 3, 4 or 5.");
            if (cellSize <= 0)
                throw new ArgumentOutOfRangeException(nameof(cellSize));

            StaticObstacles = staticObstacles;
            DynamicObstacles = dynamicObstacles ?? Array.Empty<Segment2d>();
            FillPoint = fillPoint;
            CellSize = cellSize;
            TileDim = tileDim;
            TileDimSqr = tileDim * tileDim;

            UpIngressIds = TileMath.UpIngressIds(tileDim);
            DownIngressIds = TileMath.DownIngressIds(tileDim);
            LeftIngressIds = TileMath.LeftIngressIds(tileDim);
            RightIngressIds = TileMath.RightIngressIds(tileDim);

            ComputePixelDimensions();
            RasterizeAndFill();
            ComputeTileCodes();
            ComputeInnerGridPoints();
        }

        void ComputePixelDimensions()
        {
            double minX = double.MaxValue, minY = double.MaxValue;
            double maxX = double.MinValue, maxY = double.MinValue;

            foreach (var s in StaticObstacles)
            {
                minX = Math.Min(minX, Math.Min(s.From.X, s.To.X));
                minY = Math.Min(minY, Math.Min(s.From.Y, s.To.Y));
                maxX = Math.Max(maxX, Math.Max(s.From.X, s.To.X));
                maxY = Math.Max(maxY, Math.Max(s.From.Y, s.To.Y));
            }

            BBMinPoint = new Point2d(minX, minY);
            BBMaxPoint = new Point2d(maxX, maxY);

            PixelWidth = Convert.ToInt32(Math.Ceiling((maxX - minX) / CellSize));
            PixelHeight = Convert.ToInt32(Math.Ceiling((maxY - minY) / CellSize));

            // pad so the grid splits into whole tiles
            var remX = PixelWidth % TileDim;
            var remY = PixelHeight % TileDim;
            if (remX != 0) PixelWidth += TileDim - remX;
            if (remY != 0) PixelHeight += TileDim - remY;

            TilesWidth = PixelWidth / TileDim;
            TilesHeight = PixelHeight / TileDim;
        }

        void RasterizeAndFill()
        {
            Grid = new byte[PixelWidth * PixelHeight];
            GridBool = new bool[PixelWidth * PixelHeight];
            InnerGridIds = new List<int>();

            for (int i = 0; i < Grid.Length; i++) Grid[i] = FloodFiller.BackgroundColor;

            foreach (var s in StaticObstacles) DrawObstacle(s);

            var seed = GetPixelPointFromReal(FillPoint.X, FillPoint.Y);
            if (seed.X < 0 || seed.X >= PixelWidth || seed.Y < 0 || seed.Y >= PixelHeight)
                throw new ArgumentException("Fill point lies outside the obstacle bounding box.");

            var filler = new FloodFiller();
            filler.FloodFill(Grid, GridBool, seed, PixelWidth, PixelHeight, fillColor: 26);

            // static pass done: remember which cells are "inner" — this fixes the solver index space
            for (int i = 0; i < Grid.Length; i++)
            {
                if (Grid[i] != 1) InnerGridIds.Add(i);
            }

            InnerIndexByGridId = new int[Grid.Length];
            for (int i = 0; i < InnerIndexByGridId.Length; i++) InnerIndexByGridId[i] = -1;
            for (int i = 0; i < InnerGridIds.Count; i++) InnerIndexByGridId[InnerGridIds[i]] = i;

            if (DynamicObstacles.Count > 0)
            {
                foreach (var s in DynamicObstacles) DrawObstacle(s);
                filler.ReFill(Grid, GridBool, seed, PixelWidth, PixelHeight, fillColor: 26);
            }
        }

        void DrawObstacle(Segment2d segment)
        {
            var p1 = GetPixelPointFromReal(segment.From.X, segment.From.Y);
            var p2 = GetPixelPointFromReal(segment.To.X, segment.To.Y);

            foreach (var (x, y) in Rasterizer.CellsOnSegment(p1.X, p1.Y, p2.X, p2.Y))
            {
                if (x < 0 || x >= PixelWidth || y < 0 || y >= PixelHeight) continue;
                Grid[y * PixelWidth + x] = FloodFiller.ObstacleColor;
            }
        }

        void ComputeTileCodes()
        {
            TileCodes = new int[TilesWidth * TilesHeight];
            TileOriginPoints = new List<Point2d>(TileCodes.Length);

            int t = 0;
            for (int y = 0; y <= PixelHeight - TileDim; y += TileDim)
            {
                for (int x = 0; x <= PixelWidth - TileDim; x += TileDim)
                {
                    TileCodes[t++] = ComputeTileCode(x, y);
                    TileOriginPoints.Add(GetRealPointFromPixel(x, y));
                }
            }
        }

        /// <summary>
        /// Tile code by bit shifts. Local id L reads the pixel row (TileDim-1 - L/TileDim) of the
        /// tile — bottom-up relative to bit order — which is the encoding the precomputed tables
        /// were generated with.
        /// </summary>
        public int ComputeTileCode(int originX, int originY)
        {
            int code = 0;
            for (int local = 0; local < TileDimSqr; local++)
            {
                int px = originX + local % TileDim;
                int py = originY + (TileDim - 1 - local / TileDim);
                code = (code << 1) | Grid[py * PixelWidth + px];
            }
            return code;
        }

        void ComputeInnerGridPoints()
        {
            InnerGridPoints = new List<Point2d>(InnerGridIds.Count);
            for (int i = 0; i < InnerGridIds.Count; i++)
            {
                GetPixelCoordByGridId(InnerGridIds[i], out int x, out int y);
                InnerGridPoints.Add(GetCenteredRealPointFromPixel(x, y));
            }
        }

        // ---- coordinate conversions -------------------------------------------------------

        public Point2d GetRealPointFromPixel(int x, int y)
            => new Point2d(BBMinPoint.X + x * CellSize, BBMinPoint.Y + y * CellSize);

        public Point2d GetCenteredRealPointFromPixel(int x, int y)
            => new Point2d(BBMinPoint.X + x * CellSize + CellSize / 2.0,
                           BBMinPoint.Y + y * CellSize + CellSize / 2.0);

        public PixelPoint GetPixelPointFromReal(double x, double y)
        {
            int pixelX = (int)Math.Floor((x - BBMinPoint.X) / CellSize);
            int pixelY = (int)Math.Floor((y - BBMinPoint.Y) / CellSize);
            return new PixelPoint(pixelX, pixelY);
        }

        public int GetGridIndexFromReal(Point2d point)
        {
            var pixel = GetPixelPointFromReal(point.X, point.Y);
            return pixel.Y * PixelWidth + pixel.X;
        }

        public void GetPixelCoordByGridId(int gridId, out int pixelX, out int pixelY)
        {
            pixelX = gridId % PixelWidth;
            pixelY = gridId / PixelWidth;
        }

        public void GetTileCoordsById(int tileId, out int tileX, out int tileY)
        {
            tileX = tileId % TilesWidth;
            tileY = tileId / TilesWidth;
        }

        public void GetTileCoordByPixelCoord(int pixelX, int pixelY, out int tileX, out int tileY, out int tileId)
        {
            tileX = pixelX / TileDim;
            tileY = pixelY / TileDim;
            tileId = tileY * TilesWidth + tileX;
        }

        public void GetLocalCoordByLocalId(int localId, out int localX, out int localY)
        {
            localX = localId % TileDim;
            localY = TileDim - 1 - localId / TileDim;
        }

        public void GetLocalTileCoordByPixelCoord(int pixelX, int pixelY, out int localX, out int localY, out int localId)
        {
            localX = pixelX % TileDim;
            localY = TileDim - 1 - pixelY % TileDim;
            localId = localY * TileDim + localX;
        }

        /// <summary>gridId and inner index of a tile cell; innerIndex == -1 when the cell is not inner.</summary>
        public void GetGlobalCoordByTileIdAndLocalId(int tileId, int localId, out int gridId, out int innerIndex)
        {
            var tileX = tileId % TilesWidth;
            var tileY = tileId / TilesWidth;

            GetLocalCoordByLocalId(localId, out int localX, out int localY);

            var pixelX = tileX * TileDim + localX;
            var pixelY = tileY * TileDim + localY;

            gridId = pixelY * PixelWidth + pixelX;
            innerIndex = InnerIndexByGridId[gridId];
        }

        /// <summary>Inner index of the free cell nearest to a world point (or the cell itself when free); -1 if none.</summary>
        public int FindNearestFreeInnerIndex(Point2d point)
        {
            var gridId = GetGridIndexFromReal(point);
            if (gridId >= 0 && gridId < Grid.Length && Grid[gridId] == 0)
            {
                var index = InnerIndexByGridId[gridId];
                if (index != -1) return index;
            }

            var best = -1;
            var minDist = double.MaxValue;
            for (int i = 0; i < InnerGridIds.Count; i++)
            {
                if (Grid[InnerGridIds[i]] == 1) continue;
                var dist = point.DistanceTo(InnerGridPoints[i]);
                if (dist < minDist)
                {
                    minDist = dist;
                    best = i;
                }
            }

            return best;
        }

        // ---- tile neighbours (grid of tiles) ----------------------------------------------

        public bool GetDownNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY < 1) return false;
            neighbourId = (tileY - 1) * TilesWidth + tileX;
            return true;
        }

        public bool GetUpNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY >= TilesHeight - 1) return false;
            neighbourId = (tileY + 1) * TilesWidth + tileX;
            return true;
        }

        public bool GetRightNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileX >= TilesWidth - 1) return false;
            neighbourId = tileY * TilesWidth + tileX + 1;
            return true;
        }

        public bool GetLeftNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileX < 1) return false;
            neighbourId = tileY * TilesWidth + tileX - 1;
            return true;
        }

        public bool GetDownLeftNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY < 1 || tileX < 1) return false;
            neighbourId = (tileY - 1) * TilesWidth + tileX - 1;
            return true;
        }

        public bool GetUpLeftNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY >= TilesHeight - 1 || tileX < 1) return false;
            neighbourId = (tileY + 1) * TilesWidth + tileX - 1;
            return true;
        }

        public bool GetDownRightNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY < 1 || tileX >= TilesWidth - 1) return false;
            neighbourId = (tileY - 1) * TilesWidth + tileX + 1;
            return true;
        }

        public bool GetUpRightNeighbourId(int tileX, int tileY, out int neighbourId)
        {
            neighbourId = -1;
            if (tileY >= TilesHeight - 1 || tileX >= TilesWidth - 1) return false;
            neighbourId = (tileY + 1) * TilesWidth + tileX + 1;
            return true;
        }

        // ---- cell neighbours (8-neighbour graph); true only when the target cell is free ---

        public bool GetCellDownNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY < 1) return false;
            neighbourId = (pixelY - 1) * PixelWidth + pixelX;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellUpNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY >= PixelHeight - 1) return false;
            neighbourId = (pixelY + 1) * PixelWidth + pixelX;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellRightNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelX >= PixelWidth - 1) return false;
            neighbourId = pixelY * PixelWidth + pixelX + 1;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellLeftNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelX < 1) return false;
            neighbourId = pixelY * PixelWidth + pixelX - 1;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellDownLeftNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY < 1 || pixelX < 1) return false;
            neighbourId = (pixelY - 1) * PixelWidth + pixelX - 1;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellUpLeftNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY >= PixelHeight - 1 || pixelX < 1) return false;
            neighbourId = (pixelY + 1) * PixelWidth + pixelX - 1;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellDownRightNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY < 1 || pixelX >= PixelWidth - 1) return false;
            neighbourId = (pixelY - 1) * PixelWidth + pixelX + 1;
            return Grid[neighbourId] != 1;
        }

        public bool GetCellUpRightNeighbourId(int pixelX, int pixelY, out int neighbourId)
        {
            neighbourId = -1;
            if (pixelY >= PixelHeight - 1 || pixelX >= PixelWidth - 1) return false;
            neighbourId = (pixelY + 1) * PixelWidth + pixelX + 1;
            return Grid[neighbourId] != 1;
        }
    }
}
