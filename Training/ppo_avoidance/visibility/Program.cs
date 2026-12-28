// Runs the scene's own VoxelVisibility.cs for fly_course.py, one grid at a time over stdin and stdout.
// The few Unity types it needs are declared here, so nothing of the filter is copied.
using System;
using System.IO;

namespace UnityEngine
{
    public struct Vector3
    {
        public float x, y, z;
        public Vector3(float x, float y, float z) { this.x = x; this.y = y; this.z = z; }
        public static Vector3 operator /(Vector3 a, float d) => new Vector3(a.x / d, a.y / d, a.z / d);
        public static Vector3 operator -(Vector3 a, Vector3 b) => new Vector3(a.x - b.x, a.y - b.y, a.z - b.z);
    }

    public struct Vector3Int
    {
        public int x, y, z;
        public static Vector3Int FloorToInt(Vector3 v) =>
            new Vector3Int { x = (int)Math.Floor(v.x), y = (int)Math.Floor(v.y), z = (int)Math.Floor(v.z) };
    }
}

public sealed class LocalVoxelCapture
{
    public const float Resolution = .25f;
    public class Velocity { public int id; }
    public sealed class Grid
    {
        public int[] origin, shape;
        public byte[] states;
        public ushort[] velocityIndices;
        public Velocity[] velocities;
    }
}

static class Program
{
    static void Main()
    {
        using var input = new BinaryReader(new BufferedStream(Console.OpenStandardInput(), 1 << 18));
        using var output = new BinaryWriter(new BufferedStream(Console.OpenStandardOutput(), 1 << 18));
        while (true)
        {
            float x;
            try { x = input.ReadSingle(); } catch (EndOfStreamException) { return; }
            var eye = new UnityEngine.Vector3(x, input.ReadSingle(), input.ReadSingle());
            var grid = new LocalVoxelCapture.Grid { origin = new int[3], shape = new int[3] };
            for (int i = 0; i < 3; i++) grid.origin[i] = input.ReadInt32();
            for (int i = 0; i < 3; i++) grid.shape[i] = input.ReadInt32();
            int cells = grid.shape[0] * grid.shape[1] * grid.shape[2];
            grid.velocities = new LocalVoxelCapture.Velocity[input.ReadInt32()];
            for (int i = 0; i < grid.velocities.Length; i++) grid.velocities[i] = new LocalVoxelCapture.Velocity { id = i };
            grid.states = input.ReadBytes(cells);
            grid.velocityIndices = new ushort[cells];
            Buffer.BlockCopy(input.ReadBytes(cells * 2), 0, grid.velocityIndices, 0, cells * 2);
            VoxelVisibility.Filter(grid, eye);
            output.Write(grid.velocities.Length);
            foreach (var v in grid.velocities) output.Write(v.id);
            output.Write(grid.states);
            var bytes = new byte[cells * 2];
            Buffer.BlockCopy(grid.velocityIndices, 0, bytes, 0, bytes.Length);
            output.Write(bytes);
            output.Flush();
        }
    }
}
