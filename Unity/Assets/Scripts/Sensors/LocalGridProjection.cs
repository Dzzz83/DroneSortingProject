using System;
using UnityEngine;

/// <summary>Unscaled CHW [occupancy, restriction, ROS vx, ROS vy, validity], spatial ROS Y/X.
/// Uses only this capture. The full 3D evidence remains authoritative for movement checks.</summary>
public static class LocalGridProjection
{
    public static float[] Project(LocalVoxelCapture.Grid grid, float altitude,
        float halfX, float halfY, float below, float above)
    {
        int nx = grid.shape[0], ny = grid.shape[1], nz = grid.shape[2];
        int cells = nx * ny;
        float[] channels = new float[5 * cells];
        for (int i = 0; i < cells; i++) channels[cells + i] = 1f;
        const double r = LocalVoxelCapture.Resolution;
        int low = (int)Math.Floor((altitude - (double)below) / r + 1e-8) - grid.origin[2];
        int high = (int)Math.Floor((altitude + (double)above) / r - 1e-8) - grid.origin[2];
        if (low < 0 || high >= nz) return channels;
        int[,] prefix = new int[nx + 1, ny + 1];
        bool[] known = new bool[cells];
        for (int x = 0; x < nx; x++)
        for (int y = 0; y < ny; y++)
        {
            int cell = y * nx + x;
            bool blocked = false, valid = true;
            float fastest = -1f;
            LocalVoxelCapture.Velocity selected = grid.velocities[0];
            for (int z = low; z <= high; z++)
            {
                int index = (x * ny + y) * nz + z;
                byte state = grid.states[index];
                blocked |= state != 1;
                if (state == 2) channels[cell] = 1f;
                var sample = grid.velocities[grid.velocityIndices[index]];
                valid &= state != 0 && sample.valid;
                float speed = sample.x * sample.x + sample.y * sample.y + sample.z * sample.z;
                if (speed > fastest) { fastest = speed; selected = sample; }
            }
            known[cell] = valid;
            channels[2 * cells + cell] = selected.x;
            channels[3 * cells + cell] = selected.y;
            prefix[x + 1, y + 1] = (blocked ? 1 : 0) + prefix[x, y + 1] + prefix[x + 1, y] - prefix[x, y];
        }
        for (int x = 0; x < nx; x++)
        for (int y = 0; y < ny; y++)
        {
            int cell = y * nx + x;
            int a = (int)Math.Floor(x + .5 - halfX / r + 1e-8);
            int b = (int)Math.Floor(x + .5 + halfX / r - 1e-8) + 1;
            int c = (int)Math.Floor(y + .5 - halfY / r + 1e-8);
            int d = (int)Math.Floor(y + .5 + halfY / r - 1e-8) + 1;
            if (a < 0 || c < 0 || b > nx || d > ny) continue;
            channels[cells + cell] = prefix[b, d] - prefix[a, d] - prefix[b, c] + prefix[a, c] == 0 ? 0f : 1f;
            channels[4 * cells + cell] = known[cell] ? 1f : 0f;
        }
        return channels;
    }
}
