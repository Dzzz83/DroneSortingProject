using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// What the drone remembers on the way to one goal: where it has been, how close it has
    /// got and how far it has flown since. Lets the policy notice it followed a wall the wrong
    /// way. ROS counterpart: TrailMemory in ppo_planner.py; keep the two identical.
    /// </summary>
    public class TrailMemory
    {
        public const int Directions = 16;
        public const int Size = Directions + 2;
        public const float Spacing = 0.5f;      // remember a point every half metre
        public const float ProbeDistance = 3f;  // "have I been 3 m that way?"
        public const float ProbeRadius = 1.5f;
        public const float FadeDistance = 100f; // metres flown until a point is forgotten

        private readonly List<Vector3> points = new List<Vector3>();
        private readonly List<float> flownAt = new List<float>();
        private Vector3 last;
        private float flown, best, flownAtBest;
        private bool empty = true;

        public void Clear()
        {
            points.Clear();
            flownAt.Clear();
            flown = flownAtBest = 0f;
            empty = true;
        }

        /// <summary>Call once per decision with the current position.</summary>
        public void Record(Vector3 p, float goalDistance)
        {
            if (empty)
            {
                last = p;
                best = goalDistance;
                empty = false;
            }
            flown += Flat(p, last);
            last = p;
            if (points.Count == 0 || Flat(p, points[points.Count - 1]) >= Spacing)
            {
                points.Add(p);
                flownAt.Add(flown);
            }
            if (goalDistance <= best - 0.5f)
            {
                best = goalDistance;
                flownAtBest = flown;
            }
        }

        /// <summary>Per direction (heading first, clockwise): 1 = just been there, 0 = never.
        /// Then how much farther the goal is than at best, and metres flown since then.</summary>
        public void Write(Vector3 p, Vector3 heading, float goalDistance, float[] output)
        {
            for (int d = 0; d < Directions; d++)
            {
                Vector3 probe = p + Quaternion.Euler(0f, d * 360f / Directions, 0f) * heading * ProbeDistance;
                float value = 0f;
                for (int i = points.Count - 1; i >= 0; i--) // newest first
                {
                    float fresh = 1f - (flown - flownAt[i]) / FadeDistance;
                    if (fresh <= 0f) break;
                    if (Flat(points[i], probe) > ProbeRadius) continue;
                    value = fresh;
                    break;
                }
                output[d] = value;
            }
            output[Directions] = Mathf.Clamp01((goalDistance - best) / 20f);
            output[Directions + 1] = Mathf.Clamp01((flown - flownAtBest) / 50f);
        }

        private static float Flat(Vector3 a, Vector3 b)
        {
            float x = a.x - b.x, z = a.z - b.z;
            return Mathf.Sqrt(x * x + z * z);
        }
    }
}
