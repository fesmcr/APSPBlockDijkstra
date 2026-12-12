namespace BlockDijkstra.Geometry
{
    /// <summary>A 2D point in world (real) coordinates.</summary>
    public readonly struct Point2d
    {
        public readonly double X;
        public readonly double Y;

        public Point2d(double x, double y)
        {
            X = x;
            Y = y;
        }

        public double DistanceTo(Point2d other)
        {
            var dx = X - other.X;
            var dy = Y - other.Y;
            return System.Math.Sqrt(dx * dx + dy * dy);
        }

        public override string ToString() => $"({X:0.###}, {Y:0.###})";
    }
}
