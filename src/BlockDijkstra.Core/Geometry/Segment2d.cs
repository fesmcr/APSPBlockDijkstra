namespace BlockDijkstra.Geometry
{
    /// <summary>A 2D line segment (obstacle wall).</summary>
    public readonly struct Segment2d
    {
        public readonly Point2d From;
        public readonly Point2d To;

        public Segment2d(Point2d from, Point2d to)
        {
            From = from;
            To = to;
        }

        public Segment2d(double x0, double y0, double x1, double y1)
            : this(new Point2d(x0, y0), new Point2d(x1, y1))
        {
        }

        public override string ToString() => $"{From} -> {To}";
    }
}
