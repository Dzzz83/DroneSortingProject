using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// The loaded drone's safety box exactly as ROS approves motion: world-aligned extents
    /// including the 0.25 m margin, rounded outward to whole 0.25 m occupancy cells. An
    /// obstacle touches the rounded box precisely when ROS sees an occupied cell under it.
    /// Extents measured by EnvelopeProbe; ppo_planner.py checks them against the live ones.
    /// </summary>
    public static class SafetyBox
    {
        public const float HalfX = 1.58f, HalfZ = 1.58f, Below = 1.50f, Above = 0.772f;
        public const float Cell = 0.25f;
        public const int Directions = 16;
        public const float Range = 2.0f; // with the half-width, just inside the ROS grid window
        public const float Step = 0.125f;

        public static bool Blocked(Vector3 p)
        {
            Rounded(p, out Vector3 lo, out Vector3 hi);
            return Physics.CheckBox((lo + hi) * 0.5f, (hi - lo) * 0.5f, Quaternion.identity,
                Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
        }

        /// <summary>The box at p, rounded outward to whole cells.</summary>
        internal static void Rounded(Vector3 p, out Vector3 lo, out Vector3 hi)
        {
            lo = Snap(p.x - HalfX, p.y - Below, p.z - HalfZ, false);
            hi = Snap(p.x + HalfX, p.y + Above, p.z + HalfZ, true);
        }

        internal static Vector3 Snap(float x, float y, float z, bool up)
        {
            const float e = 1e-4f; // tolerate float32 world coordinates lying on a cell edge
            return up
                ? new Vector3(Mathf.Ceil(x / Cell - e), Mathf.Ceil(y / Cell - e), Mathf.Ceil(z / Cell - e)) * Cell
                : new Vector3(Mathf.Floor(x / Cell + e), Mathf.Floor(y / Cell + e), Mathf.Floor(z / Cell + e)) * Cell;
        }

        /// <summary>Free travel (0..range, in Step increments) in each direction, starting at
        /// the heading and going clockwise seen from above.</summary>
        public static void Measure(Vector3 p, Vector3 heading, float[] travel, float range = Range)
        {
            // A box one cell larger contains every rounded box, so one cast clears open directions.
            Vector3 half = new Vector3(HalfX + Cell, (Below + Above) * 0.5f + Cell, HalfZ + Cell);
            Vector3 centre = p + Vector3.up * (Above - Below) * 0.5f;
            bool near = Physics.CheckBox(centre, half, Quaternion.identity, Physics.DefaultRaycastLayers,
                QueryTriggerInteraction.Ignore);
            int steps = Mathf.RoundToInt(range / Step);
            for (int i = 0; i < Directions; i++)
            {
                Vector3 d = Quaternion.Euler(0f, i * 360f / Directions, 0f) * heading;
                int k = 1;
                if (!near)
                {
                    if (!Physics.BoxCast(centre, half, d, out RaycastHit hit, Quaternion.identity, range,
                            Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                    {
                        travel[i] = range;
                        continue;
                    }
                    k = Mathf.Max(1, Mathf.FloorToInt(hit.distance / Step));
                }
                while (k <= steps && !Blocked(p + d * (k * Step))) k++;
                travel[i] = (k - 1) * Step;
            }
        }
    }
}
