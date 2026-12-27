using System;
using System.Collections.Generic;
using UnityEngine;

/// <summary>Visibility to voxel centres in the ROS world-aligned grid. No physics queries.</summary>
public static class VoxelVisibility
{
    public static void Filter(LocalVoxelCapture.Grid grid, Vector3 rosPosition)
    {
        Vector3 eye = rosPosition / LocalVoxelCapture.Resolution -
            new Vector3(grid.origin[0], grid.origin[1], grid.origin[2]);
        Vector3Int start = Vector3Int.FloorToInt(eye);
        int nz = grid.shape[2], stride = grid.shape[1] * nz;
        int origin = start.x * stride + start.y * nz + start.z;

        // Keep the original blockers throughout the pass, including hidden surfaces.
        byte[] visible = new byte[grid.states.Length];
        var samples = new List<LocalVoxelCapture.Velocity> { grid.velocities[0], grid.velocities[1] };
        var remap = new ushort[grid.velocities.Length];
        // Every target on the same plane shares an initial crossing calculation.
        var xs = Planes(eye.x, start.x, grid.shape[0], stride);
        var ys = Planes(eye.y, start.y, grid.shape[1], nz);
        var zs = Planes(eye.z, start.z, nz, 1);
        int index = 0;
        for (int x = 0; x < grid.shape[0]; x++)
        for (int y = 0; y < grid.shape[1]; y++)
        for (int z = 0; z < nz; z++, index++)
        {
            if (!Visible(grid.states, origin, index, xs[x], ys[y], zs[z]))
            {
                grid.velocityIndices[index] = 0;
                continue;
            }
            visible[index] = grid.states[index];
            // Rebuild in first-visible order so hidden objects cannot leak via table entries or IDs.
            ushort sample = grid.velocityIndices[index];
            if (sample < 2) continue;
            if (remap[sample] == 0)
            {
                remap[sample] = (ushort)samples.Count;
                samples.Add(grid.velocities[sample]);
            }
            grid.velocityIndices[index] = remap[sample];
        }
        grid.states = visible;
        grid.velocities = samples.ToArray();
    }

    static Axis[] Planes(double eye, int start, int count, int stride)
    {
        var planes = new Axis[count];
        for (int i = 0; i < count; i++) planes[i] = new Axis(eye, start, i, stride);
        return planes;
    }

    // Parametric distance to each successive grid plane along a sight line.
    struct Axis
    {
        public double next;
        public readonly double interval;
        public readonly int step;

        public Axis(double eye, int start, int target, int stride)
        {
            step = target > start ? stride : -stride;
            interval = 1 / Math.Abs(target + .5 - eye);
            next = target == start ? double.PositiveInfinity :
                (target > start ? start + 1 - eye : eye - start) * interval;
        }
    }

    static bool Visible(byte[] states, int cell, int target, Axis x, Axis y, Axis z)
    {
        while (cell != target)
        {
            if (states[cell] != 1) return false;
            double first = x.next < y.next ? x.next : y.next;
            double crossing = (first < z.next ? first : z.next) + 1e-10;
            // At an edge or corner, check every touched neighbour before stepping diagonally.
            bool crossX = x.next <= crossing;
            bool crossY = y.next <= crossing;
            bool crossZ = z.next <= crossing;
            if (crossX && (crossY || crossZ) && states[cell + x.step] != 1) return false;
            if (crossY && (crossX || crossZ) && states[cell + y.step] != 1) return false;
            if (crossZ && (crossX || crossY) && states[cell + z.step] != 1) return false;
            if (crossX && crossY && crossZ && (states[cell + x.step + y.step] != 1 ||
                states[cell + x.step + z.step] != 1 || states[cell + y.step + z.step] != 1)) return false;
            if (crossX) { cell += x.step; x.next += x.interval; }
            if (crossY) { cell += y.step; y.next += y.interval; }
            if (crossZ) { cell += z.step; z.next += z.interval; }
        }
        return true;
    }
}
