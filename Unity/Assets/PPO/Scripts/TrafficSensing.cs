using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// What the "traffic_v1" policy sees of obstacles, static and moving. ROS computes the same
    /// values from /drone/occupancy cells and velocities (ppo_traffic.py); keep the two identical.
    /// Obstacles are assumed to keep their current velocity.
    /// </summary>
    public sealed class TrafficSensing
    {
        public const int Directions = SafetyBox.Directions;
        public const int Size = 2 * Directions + 6;
        public const float Range = 3f;
        public const float HoldSeconds = 3f, HoldStep = 0.1f;
        public const float WindowCells = 24; // half of ROS's 48-cell window

        /// <summary>A moving box, world-aligned.</summary>
        public struct Box
        {
            public Vector3 Min, Max, Velocity;
        }

        private readonly float[] travel = new float[Directions];
        private readonly List<Box> seen = new List<Box>();
        private float lag;

        /// <summary>Per direction (heading first, clockwise): how far the safety box can move now,
        /// then how far if movers keep going while it flies at `speed`. Then how long it can stay,
        /// and the nearest mover: seen, position and velocity ahead and to the right.</summary>
        /// <param name="staleSeconds">Age of the sensed mover positions.</param>
        /// <param name="lagSeconds">The age the predictions correct for; ideally the same.</param>
        public void Write(Vector3 p, Vector3 heading, float speed, List<Box> movers, float staleSeconds,
            float lagSeconds, float[] output)
        {
            SafetyBox.Measure(p, heading, travel, Range);
            lag = 0f;
            int steps = Mathf.RoundToInt(Range / SafetyBox.Step);

            Sense(p, movers, staleSeconds);
            for (int d = 0; d < Directions; d++) output[d] = Free(p, Direction(heading, d), travel[d], steps, 0f) / Range;
            lag = lagSeconds;
            for (int d = 0; d < Directions; d++)
                output[Directions + d] = Free(p, Direction(heading, d), travel[d], steps, 1f / speed) / Range;

            int hold = 0, holdSteps = Mathf.RoundToInt(HoldSeconds / HoldStep);
            while (hold < holdSteps && !Hit(p, (hold + 1) * HoldStep)) hold++;
            int o = 2 * Directions;
            output[o] = hold / (float)holdSteps;
            WriteNearest(p, heading, output, o + 1);
        }

        private static Vector3 Direction(Vector3 heading, int d) =>
            Quaternion.Euler(0f, d * 360f / Directions, 0f) * heading;

        private float Free(Vector3 p, Vector3 direction, float limit, int steps, float secondsPerMetre)
        {
            if (seen.Count == 0) return limit;
            for (int k = 1; k <= steps; k++)
            {
                float metres = k * SafetyBox.Step;
                if (metres > limit + 1e-4f) break;
                if (Hit(p + direction * metres, metres * secondsPerMetre)) return metres - SafetyBox.Step;
            }
            return limit;
        }

        /// <summary>Would the drone's rounded box at p touch a mover `seconds` from now?</summary>
        private bool Hit(Vector3 p, float seconds)
        {
            foreach (Box b in seen)
                if (Overlaps(p - b.Velocity * (seconds + lag), b)) return true;
            return false;
        }

        public static bool Overlaps(Vector3 p, Box b)
        {
            SafetyBox.Rounded(p, out Vector3 lo, out Vector3 hi);
            const float e = 1e-4f;
            return lo.x < b.Max.x - e && hi.x > b.Min.x + e && lo.y < b.Max.y - e && hi.y > b.Min.y + e &&
                lo.z < b.Max.z - e && hi.z > b.Min.z + e;
        }

        // ROS sees whole occupied cells inside a window around the drone.
        private void Sense(Vector3 p, List<Box> movers, float stale)
        {
            seen.Clear();
            const float cell = SafetyBox.Cell, side = WindowCells * SafetyBox.Cell;
            float x = Mathf.Floor(p.x / cell) * cell, z = Mathf.Floor(p.z / cell) * cell;
            foreach (Box mover in movers)
            {
                Vector3 a = mover.Min - mover.Velocity * stale, b = mover.Max - mover.Velocity * stale;
                Vector3 min = SafetyBox.Snap(a.x, a.y, a.z, false), max = SafetyBox.Snap(b.x, b.y, b.z, true);
                min.x = Mathf.Max(min.x, x - side); max.x = Mathf.Min(max.x, x + side);
                min.z = Mathf.Max(min.z, z - side); max.z = Mathf.Min(max.z, z + side);
                if (min.x >= max.x || min.z >= max.z) continue;
                seen.Add(new Box { Min = min, Max = max, Velocity = mover.Velocity });
            }
        }

        private void WriteNearest(Vector3 p, Vector3 heading, float[] output, int o)
        {
            for (int i = 0; i < 5; i++) output[o + i] = 0f;
            Vector3 right = Vector3.Cross(Vector3.up, heading);
            float best = float.PositiveInfinity;
            foreach (Box b in seen)
            {
                // Only movers at the drone's height matter; a zero velocity is a static obstacle.
                if (b.Velocity == Vector3.zero || b.Max.y <= p.y - SafetyBox.Below || b.Min.y >= p.y + SafetyBox.Above) continue;
                Vector3 q = p - b.Velocity * lag;
                Vector3 gap = new Vector3(Mathf.Clamp(q.x, b.Min.x, b.Max.x) - q.x, 0f, Mathf.Clamp(q.z, b.Min.z, b.Max.z) - q.z);
                if (gap.sqrMagnitude >= best) continue;
                best = gap.sqrMagnitude;
                output[o] = 1f;
                output[o + 1] = Vector3.Dot(gap, heading) / 6f;
                output[o + 2] = Vector3.Dot(gap, right) / 6f;
                output[o + 3] = Mathf.Clamp(Vector3.Dot(b.Velocity, heading) / 2f, -1.5f, 1.5f);
                output[o + 4] = Mathf.Clamp(Vector3.Dot(b.Velocity, right) / 2f, -1.5f, 1.5f);
            }
        }
    }
}
