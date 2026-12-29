using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>Instantaneous world m/s at the collider centre, after this frame's movement.
/// Scripted movers implement this instead of estimating velocity between captures.</summary>
public interface IObstacleVelocity
{
    Vector3 VelocityAt(Vector3 worldPoint);
}

/// <summary>Shared local 3D evidence for warehouse transport and training observations.</summary>
public sealed class LocalVoxelCapture
{
    public const float Resolution = .25f;
    public const int Height = 24;
    readonly Collider[] overlaps = new Collider[128];
    readonly bool occluded;

    public LocalVoxelCapture() : this(Environment.GetEnvironmentVariable("DRONE_VISIBILITY") switch
    {
        null or "occluded" => true,
        "ideal" => false,
        _ => throw new InvalidOperationException("DRONE_VISIBILITY must be occluded or ideal.")
    }) { }

    public LocalVoxelCapture(bool occluded) => this.occluded = occluded;

    [Serializable]
    public class Velocity
    {
        public float x, y, z; // ROS world X/Y/Z, metres per second.
        public bool valid = true;
    }

    [Serializable]
    public sealed class Grid
    {
        public int[] origin, shape;
        public byte[] states;
        public ushort[] velocityIndices;
        public Velocity[] velocities;
    }

    public Grid Capture(Vector3 unityRoot, Transform excludedAssembly, int side, bool skipEmptyChunks = true)
    {
        if (side != 32 && side != 48 && side != 64)
            throw new ArgumentOutOfRangeException(nameof(side));
        Physics.SyncTransforms();
        Vector3 root = DroneRosFrames.ToRosWorld(unityRoot);
        int[] origin = { Mathf.FloorToInt(root.x / Resolution) - side / 2,
            Mathf.FloorToInt(root.y / Resolution) - side / 2,
            Mathf.FloorToInt(root.z / Resolution) - Height / 2 };
        var grid = new Grid { origin = origin, shape = new[] { side, side, Height },
            states = new byte[side * side * Height], velocityIndices = new ushort[side * side * Height] };
        // 0 is observed static/free; 1 is unknown velocity (e.g. saturated queries).
        bool[] candidates = skipEmptyChunks ? OccupiedChunks(origin, side, excludedAssembly) : null;
        var velocities = new List<Velocity> { new Velocity(), new Velocity { valid = false } };
        var samples = new Dictionary<ulong, ushort>();
        for (int x = 0; x < side; x++)
        for (int y = 0; y < side; y++)
        for (int z = 0; z < Height; z++)
        {
            int index = (x * side + y) * Height + z;
            if (candidates != null && !candidates[index])
            {
                grid.states[index] = 1;
                continue;
            }
            Vector3 center = DroneRosFrames.FromRos(new Vector3(origin[0] + x + .5f,
                origin[1] + y + .5f, origin[2] + z + .5f) * Resolution);
            int count = Physics.OverlapBoxNonAlloc(center, Vector3.one * (Resolution * .5f), overlaps,
                Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore);
            grid.states[index] = count == overlaps.Length ? (byte)2 : (byte)1;
            if (count == overlaps.Length)
            {
                grid.velocityIndices[index] = 1;
                continue;
            }
            float fastest = -1f;
            ulong selectedId = ulong.MaxValue;
            bool unknown = false;
            for (int i = 0; i < count; i++)
            {
                Collider obstacle = overlaps[i];
                if (excludedAssembly != null && obstacle.transform.IsChildOf(excludedAssembly)) continue;
                grid.states[index] = 2;
                ulong id = EntityId.ToULong(obstacle.GetEntityId());
                if (!samples.TryGetValue(id, out ushort reference))
                {
                    Vector3 velocity = ReadVelocity(obstacle);
                    if (!Finite(velocity) || velocities.Count >= ushort.MaxValue) reference = 1;
                    else if (velocity.x == 0f && velocity.y == 0f && velocity.z == 0f) reference = 0;
                    else
                    {
                        reference = (ushort)velocities.Count;
                        Vector3 ros = DroneRosFrames.ToRosWorld(velocity);
                        velocities.Add(new Velocity { x = ros.x, y = ros.y, z = ros.z });
                    }
                    samples.Add(id, reference);
                }
                if (reference == 1) { unknown = true; continue; }
                Velocity sample = velocities[reference];
                float speedSquared = sample.x * sample.x + sample.y * sample.y + sample.z * sample.z;
                // Entity IDs give a stable tie break within this physical scene/run.
                if (speedSquared > fastest || (speedSquared == fastest && id < selectedId))
                {
                    fastest = speedSquared;
                    selectedId = id;
                    grid.velocityIndices[index] = reference;
                }
            }
            if (unknown) grid.velocityIndices[index] = 1;
        }
        grid.velocities = velocities.ToArray();
        if (occluded) VoxelVisibility.Filter(grid, root);
        return grid;
    }

    /// <summary>A clear 1 m chunk certifies all its voxels free. Any overlap or
    /// saturation falls back to the original per-voxel queries, including surfaces
    /// of nonconvex meshes. This changes cost, never occupied-cell geometry.</summary>
    bool[] OccupiedChunks(int[] origin, int side, Transform excludedAssembly)
    {
        const int width = 4;
        var candidates = new bool[side * side * Height];
        for (int x = 0; x < side; x += width)
        for (int y = 0; y < side; y += width)
        for (int z = 0; z < Height; z += width)
        {
            Vector3 center = DroneRosFrames.FromRos(new Vector3(origin[0] + x + width * .5f,
                origin[1] + y + width * .5f, origin[2] + z + width * .5f) * Resolution);
            int count = Physics.OverlapBoxNonAlloc(center, Vector3.one * (Resolution * width * .5f),
                overlaps, Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore);
            bool occupied = count == overlaps.Length;
            for (int i = 0; i < count && !occupied; i++)
                occupied = excludedAssembly == null || !overlaps[i].transform.IsChildOf(excludedAssembly);
            if (!occupied) continue;
            for (int dx = 0; dx < width; dx++)
            for (int dy = 0; dy < width; dy++)
            for (int dz = 0; dz < width; dz++)
                candidates[((x + dx) * side + y + dy) * Height + z + dz] = true;
        }
        return candidates;
    }

    public bool CellOccupied(Vector3 center, Transform excludedAssembly)
    {
        int count = Physics.OverlapBoxNonAlloc(center, Vector3.one * (Resolution * .5f), overlaps,
            Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore);
        if (count == overlaps.Length) return true;
        for (int i = 0; i < count; i++)
            if (!overlaps[i].transform.IsChildOf(excludedAssembly)) return true;
        return false;
    }

    static Vector3 ReadVelocity(Collider obstacle)
    {
        foreach (var behaviour in obstacle.GetComponentsInParent<MonoBehaviour>())
            if (behaviour is IObstacleVelocity provider)
                return behaviour.isActiveAndEnabled ? provider.VelocityAt(obstacle.bounds.center) : Vector3.zero;
        Rigidbody body = obstacle.attachedRigidbody;
        return body == null ? Vector3.zero : body.GetPointVelocity(obstacle.bounds.center);
    }

    static bool Finite(Vector3 value) =>
        !float.IsNaN(value.x) && !float.IsInfinity(value.x) &&
        !float.IsNaN(value.y) && !float.IsInfinity(value.y) &&
        !float.IsNaN(value.z) && !float.IsInfinity(value.z);

    public static string EncodeIndices(ushort[] indices)
    {
        byte[] bytes = new byte[indices.Length * 2];
        for (int i = 0; i < indices.Length; i++)
        {
            bytes[2 * i] = (byte)indices[i];
            bytes[2 * i + 1] = (byte)(indices[i] >> 8);
        }
        return Convert.ToBase64String(bytes);
    }
}
