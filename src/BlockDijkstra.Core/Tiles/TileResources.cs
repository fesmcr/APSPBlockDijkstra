using System;
using System.IO;
using System.Reflection;

namespace BlockDijkstra.Tiles
{
    /// <summary>
    /// Readers for the tile table binary format: int32 count followed by count payload elements,
    /// little-endian. The 3x3 tables are embedded in this assembly.
    /// </summary>
    public static class TileResources
    {
        const string ResourcePrefix = "BlockDijkstra.Tiles.";

        public static Stream OpenEmbedded(string name)
        {
            var stream = typeof(TileResources).GetTypeInfo().Assembly
                .GetManifestResourceStream(ResourcePrefix + name);

            if (stream == null)
                throw new FileNotFoundException($"Embedded tile resource '{ResourcePrefix}{name}' not found.");

            return stream;
        }

        public static int[] ReadIntArray(Stream stream)
        {
            using (var br = new BinaryReader(stream))
            {
                int count = br.ReadInt32();
                var arr = new int[count];
                for (int i = 0; i < count; i++) arr[i] = br.ReadInt32();
                return arr;
            }
        }

        public static float[] ReadFloatArray(Stream stream)
        {
            using (var br = new BinaryReader(stream))
            {
                int count = br.ReadInt32();
                var arr = new float[count];
                for (int i = 0; i < count; i++) arr[i] = br.ReadSingle();
                return arr;
            }
        }

        public static byte[] ReadByteArray(Stream stream)
        {
            using (var br = new BinaryReader(stream))
            {
                int count = br.ReadInt32();
                return br.ReadBytes(count);
            }
        }

        public static void WriteIntArray(Stream stream, int[] data)
        {
            using (var bw = new BinaryWriter(stream))
            {
                bw.Write(data.Length);
                foreach (var v in data) bw.Write(v);
            }
        }

        public static void WriteFloatArray(Stream stream, float[] data)
        {
            using (var bw = new BinaryWriter(stream))
            {
                bw.Write(data.Length);
                foreach (var v in data) bw.Write(v);
            }
        }

        public static void WriteByteArray(Stream stream, byte[] data)
        {
            using (var bw = new BinaryWriter(stream))
            {
                bw.Write(data.Length);
                bw.Write(data);
            }
        }
    }
}
