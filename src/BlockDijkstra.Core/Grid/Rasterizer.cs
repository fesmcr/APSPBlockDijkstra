using System;
using System.Collections.Generic;

namespace BlockDijkstra.Grid
{
    /// <summary>Line rasterization of obstacle walls into grid cells (Bresenham 1977).</summary>
    public static class Rasterizer
    {
        /// <summary>
        /// Supercover ("conservative") rasterization: yields every cell the segment passes through,
        /// including the corner-adjacent cells that thin Bresenham skips. Use this for obstacle walls
        /// so a tilted line fully covers the cells it crosses and the (4-connected) flood fill cannot
        /// leak diagonally through it.
        /// </summary>
        public static IEnumerable<(int X, int Y)> CellsOnSegment(int x0, int y0, int x1, int y1)
        {
            int dx = Math.Abs(x1 - x0);
            int dy = Math.Abs(y1 - y0);
            int x = x0, y = y0;
            int n = 1 + dx + dy;
            int xInc = (x1 > x0) ? 1 : -1;
            int yInc = (y1 > y0) ? 1 : -1;
            int error = dx - dy;
            dx *= 2;
            dy *= 2;

            for (; n > 0; --n)
            {
                yield return (x, y);

                // At an exact corner crossing (error == 0) we deliberately step a single axis
                // rather than cutting the corner diagonally, so the path stays strictly
                // 4-connected and a flood fill cannot slip through a 45-degree wall.
                if (error >= 0)
                {
                    x += xInc;
                    error -= dy;
                }
                else
                {
                    y += yInc;
                    error += dx;
                }
            }
        }

        public static IEnumerable<(int X, int Y)> PointsOnLine(int x0, int y0, int x1, int y1)
        {
            bool steep = Math.Abs(y1 - y0) > Math.Abs(x1 - x0);
            if (steep)
            {
                int t;
                t = x0; x0 = y0; y0 = t;
                t = x1; x1 = y1; y1 = t;
            }
            if (x0 > x1)
            {
                int t;
                t = x0; x0 = x1; x1 = t;
                t = y0; y0 = y1; y1 = t;
            }
            int dx = x1 - x0;
            int dy = Math.Abs(y1 - y0);
            int error = dx / 2;
            int ystep = (y0 < y1) ? 1 : -1;
            int y = y0;
            for (int x = x0; x <= x1; x++)
            {
                yield return (steep ? y : x, steep ? x : y);
                error -= dy;
                if (error < 0)
                {
                    y += ystep;
                    error += dx;
                }
            }
        }
    }
}
