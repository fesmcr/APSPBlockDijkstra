using System.Collections.Generic;
using BlockDijkstra.Geometry;

namespace BlockDijkstra.Grid
{
    /// <summary>
    /// Queue-linear flood filler over a byte grid.
    /// Input grid encoding: BackgroundColor = fillable, ObstacleColor = wall.
    /// Output invariant: after FloodFill the grid contains only 0 (free, reached from the seed)
    /// and 1 (blocked: walls plus anything the fill could not reach). The intermediate fill color never leaks out.
    /// </summary>
    public class FloodFiller
    {
        internal const byte BackgroundColor = 1;
        internal const byte ObstacleColor = 2;

        byte[] _grid;
        bool[] _pixelsChecked;
        int _width;
        int _height;
        byte _fillColor;
        FloodFillRangeQueue _ranges;

        /// <summary>Re-runs the fill on a 0/1 grid (e.g. after obstacle edits): restores the 1/2 encoding first.</summary>
        public List<int> ReFill(byte[] grid, bool[] gridBool, PixelPoint seed, int width, int height, byte fillColor)
        {
            for (int i = 0; i < grid.Length; i++)
            {
                grid[i] = grid[i] == 0 ? BackgroundColor : ObstacleColor;
            }

            return FloodFill(grid, gridBool, seed, width, height, fillColor);
        }

        /// <summary>
        /// Flood fills from the seed and normalizes the grid to 0 = free / 1 = blocked.
        /// Returns the grid ids of free cells in ascending order. gridBool (optional)
        /// receives true for blocked cells.
        /// </summary>
        public List<int> FloodFill(byte[] grid, bool[] gridBool, PixelPoint seed, int width, int height, byte fillColor)
        {
            _grid = grid;
            _width = width;
            _height = height;
            _fillColor = fillColor;

            _ranges = new FloodFillRangeQueue(((width + height) / 2) * 5);
            _pixelsChecked = new bool[width * height];

            int x = seed.X;
            int y = seed.Y;

            LinearFill(x, y);

            while (_ranges.Count > 0)
            {
                var range = _ranges.Dequeue();

                int downPxIdx = (width * (range.Y + 1)) + range.StartX;
                int upPxIdx = (width * (range.Y - 1)) + range.StartX;
                int upY = range.Y - 1;
                int downY = range.Y + 1;

                for (int i = range.StartX; i <= range.EndX; i++)
                {
                    if (range.Y > 0 && !_pixelsChecked[upPxIdx] && grid[upY * width + i] != ObstacleColor)
                        LinearFill(i, upY);

                    if (range.Y < height - 1 && downPxIdx < _pixelsChecked.Length
                        && !_pixelsChecked[downPxIdx] && grid[downY * width + i] != ObstacleColor)
                        LinearFill(i, downY);

                    downPxIdx++;
                    upPxIdx++;
                }
            }

            var freeGridIds = new List<int>();
            for (int i = 0; i < grid.Length; i++)
            {
                if (grid[i] != fillColor)
                {
                    grid[i] = 1;
                    if (gridBool != null) gridBool[i] = true;
                }
                else
                {
                    grid[i] = 0;
                    if (gridBool != null) gridBool[i] = false;
                    freeGridIds.Add(i);
                }
            }

            return freeGridIds;
        }

        void LinearFill(int x, int y)
        {
            // fill leftwards from (x, y)
            int lFillLoc = x;
            int idx = y * _width + x;
            while (true)
            {
                _grid[idx] = _fillColor;
                _pixelsChecked[idx] = true;

                lFillLoc--;
                idx--;
                if (lFillLoc <= 0 || _pixelsChecked[idx] || _grid[idx] == ObstacleColor)
                    break;
            }
            lFillLoc++;

            // fill rightwards from (x, y)
            int rFillLoc = x;
            idx = y * _width + x;
            while (true)
            {
                _grid[idx] = _fillColor;
                _pixelsChecked[idx] = true;

                rFillLoc++;
                idx++;
                if (rFillLoc >= _width || _pixelsChecked[idx] || _grid[idx] == ObstacleColor)
                    break;
            }
            rFillLoc--;

            _ranges.Enqueue(new FloodFillRange(lFillLoc, rFillLoc, y));
        }

        struct FloodFillRange
        {
            internal readonly int StartX;
            internal readonly int EndX;
            internal readonly int Y;

            internal FloodFillRange(int startX, int endX, int y)
            {
                StartX = startX;
                EndX = endX;
                Y = y;
            }
        }

        class FloodFillRangeQueue
        {
            FloodFillRange[] _array;
            int _size;
            int _head;

            internal int Count => _size;

            internal FloodFillRangeQueue(int initialSize)
            {
                _array = new FloodFillRange[System.Math.Max(initialSize, 16)];
            }

            internal void Enqueue(FloodFillRange r)
            {
                if (_size + _head == _array.Length)
                {
                    var newArray = new FloodFillRange[2 * _array.Length];
                    System.Array.Copy(_array, _head, newArray, 0, _size);
                    _array = newArray;
                    _head = 0;
                }
                _array[_head + _size++] = r;
            }

            internal FloodFillRange Dequeue()
            {
                var range = _array[_head];
                _head++;
                _size--;
                return range;
            }
        }
    }
}
