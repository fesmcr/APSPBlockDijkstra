namespace BlockDijkstra.Geometry
{
    /// <summary>Integer cell (pixel) coordinates on the rasterized grid.</summary>
    public readonly struct PixelPoint
    {
        public readonly int X;
        public readonly int Y;

        public PixelPoint(int x, int y)
        {
            X = x;
            Y = y;
        }

        public override string ToString() => $"[{X}, {Y}]";
    }
}
