using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Physical loaded contact, distinct from the enlarged approval box.
    /// World-aligned physical extents remove the shared 0.25 m movement margin.
    /// Relative segment/AABB tests catch translating proxies between decisions,
    /// including a proxy crossing completely through a stationary drone.</summary>
    public static class LoadedTrainingContact
    {
        private static readonly Vector3 Half = new Vector3(SafetyBox.HalfX - .25f,
            (SafetyBox.Below + SafetyBox.Above) * .5f - .25f, SafetyBox.HalfZ - .25f);
        private static readonly Vector3 Offset = Vector3.up * (SafetyBox.Above - SafetyBox.Below) * .5f;

        public static bool StaticSweep(Vector3 from, Vector3 to)
        {
            Vector3 centre = from + Offset;
            foreach (Collider hit in Physics.OverlapBox(centre, Half, Quaternion.identity,
                Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                if (!hit.GetComponentInParent<PilotObstacleMotion>()) return true;
            Vector3 delta = to - from;
            if (delta.sqrMagnitude == 0f) return false;
            foreach (RaycastHit hit in Physics.BoxCastAll(centre, Half, delta.normalized,
                Quaternion.identity, delta.magnitude, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                if (!hit.collider.GetComponentInParent<PilotObstacleMotion>()) return true;
            return false;
        }

        public static bool MovingSweep(Vector3 from, Vector3 to, PilotObstacleMotion mover)
        {
            return Touches(from, to, mover.Previous, mover.transform.position, mover.HalfSize);
        }

        public static bool Touches(Vector3 from, Vector3 to, Vector3 moverFrom, Vector3 moverTo, Vector3 moverHalf) =>
            SegmentBox(from + Offset - moverFrom, to + Offset - moverTo, Half + moverHalf);

        /// <summary>The loaded drone's own extents at p, without the movement margin.</summary>
        public static void Bounds(Vector3 p, out Vector3 lo, out Vector3 hi)
        {
            lo = p + Offset - Half;
            hi = p + Offset + Half;
        }

        public static bool SegmentBox(Vector3 start, Vector3 end, Vector3 half)
        {
            float low = 0f, high = 1f;
            for (int axis = 0; axis < 3; axis++)
            {
                float delta = end[axis] - start[axis];
                if (Mathf.Abs(delta) < 1e-8f)
                {
                    if (Mathf.Abs(start[axis]) > half[axis]) return false;
                    continue;
                }
                float a = (-half[axis] - start[axis]) / delta, b = (half[axis] - start[axis]) / delta;
                low = Mathf.Max(low, Mathf.Min(a, b));
                high = Mathf.Min(high, Mathf.Max(a, b));
                if (low > high) return false;
            }
            return true;
        }
    }
}
