using UnityEngine;

// All positions are Unity world X,Z. The optional approach polyline describes
// bends before the crossing, not commands to the drone.
[System.Serializable]
public sealed class CrossingPrediction
{
    [Min(.1f)] public float leadSeconds = 6f;
    [Tooltip("Start this many seconds before the normal approach window, keeping the nominal crossing pace.")]
    [Min(0f)] public float advanceSeconds;
    [Tooltip("Fixed starting speed for predicted crossings. Zero calculates speed at launch.")]
    [Min(0f)] public float initialSpeed;
    [Min(0f)] public float fallbackRadius;
    [Tooltip("Travel time for proximity-only launches. Zero uses leadSeconds.")]
    [Min(0f)] public float fallbackSeconds;
    public float LaunchSpeed { get; private set; }
    public Vector2[] approach = System.Array.Empty<Vector2>();
    public float Eta { get; private set; } = float.PositiveInfinity;
    public float Speed { get; private set; }
    public Vector2 LastStep { get; private set; }
    public float CrossingX { get; private set; }

    Transform tracked;
    Vector2 previous, velocity;
    float elapsed;

    // Continue sampling with the same velocity history while preserving the launch
    // estimate for replay diagnostics. The approach points are read-only during a run.
    public CrossingPrediction ContinueTracking() => (CrossingPrediction)MemberwiseClone();

    public void Reset()
    {
        tracked = null;
        LastStep = Vector2.zero;
        elapsed = Speed = 0f;
        velocity = Vector2.zero;
        Eta = float.PositiveInfinity;
    }

    public bool Due(Transform drone, float dt, Vector3 start, float endX, float z,
                    float speed, float radius = 0f, float halfWidth = 0f, float reverseRange = 0f, bool fixedSpeed = false)
    {
        Eta = float.PositiveInfinity;
        if (!drone || !drone.gameObject.activeInHierarchy) { Reset(); return false; }
        Vector2 p = new Vector2(drone.position.x, drone.position.z);
        Vector2 step = p - previous;
        previous = p;
        if (tracked != drone || step.sqrMagnitude > 1f)
        {
            Reset();
            tracked = drone;
            return false;
        }

        // Smooth the discrete position commands over several physics ticks.
        LastStep = step;
        elapsed = Mathf.Min(.32f, elapsed + dt);
        velocity = Vector2.Lerp(velocity, step / dt, dt / elapsed);
        Speed = velocity.magnitude;
        if (p.y >= z || Speed < .02f || step.sqrMagnitude == 0f) return false;

        // A lateral leg can still lead into a known turn. Extrapolate only
        // when actually advancing toward the crossing plane.
        float distance = float.PositiveInfinity, x = p.x;
        if (step.y > 0f && velocity.y >= .02f)
        {
            distance = (z - p.y) * Speed / velocity.y;
            x += velocity.x * (z - p.y) / velocity.y;
        }
        // Use remaining arc length on a known bend only while following it.
        // Outside the corridor a replanned flight uses its observed heading.
        float tail = 0f, best = 1f;
        for (int i = approach.Length - 1; i > 0; --i)
        {
            Vector2 a = approach[i-1], b = approach[i], segment = b - a;
            float length = segment.magnitude;
            if (length < .001f) continue;
            Vector2 along = segment / length;
            float projection = Vector2.Dot(p - a, along);
            Vector2 error = p - (a + along * projection);
            if (projection >= 0 && projection <= length && error.sqrMagnitude < best &&
                Vector2.Dot(velocity, along) > .85f * Speed)
            {
                best = error.sqrMagnitude;
                distance = tail + length - projection;
                x = approach[approach.Length-1].x + error.x;
            }
            tail += length;
        }

        float beginX = start.x + radius;
        CrossingX = Mathf.Clamp(x, Mathf.Min(beginX - reverseRange, endX), Mathf.Max(beginX, endX));
        if (float.IsInfinity(distance) || Mathf.Abs(x - CrossingX) > halfWidth)
        {
            // On a detour, approach the nearest point on the straight crossing.
            // Keep the normal pace even if the drone is already close.
            if (fallbackRadius <= 0f) return false;
            CrossingX = Mathf.Clamp(p.x, Mathf.Min(beginX - reverseRange, endX), Mathf.Max(beginX, endX));
            Vector2 gap = new Vector2(CrossingX, z) - p;
            if (gap.sqrMagnitude > fallbackRadius * fallbackRadius ||
                Vector2.Dot(gap, step) <= 0f) return false;
            float duration = fallbackSeconds > 0f ? fallbackSeconds : leadSeconds;
            LaunchSpeed = Mathf.Clamp((radius * Mathf.PI * .5f + Mathf.Abs(CrossingX - beginX)) / duration, .1f, speed);
            return true;
        }
        Eta = distance / Speed;
        float path = radius * Mathf.PI * .5f + Mathf.Abs(CrossingX - beginX);
        // A fixed-speed walker waits until the remaining travel time matches the approach.
        float travelSeconds = fixedSpeed ? path / speed : leadSeconds;
        if (Eta > travelSeconds + advanceSeconds) return false;
        // Commit once. A late prediction must never cause an unbounded sprint.
        if (fixedSpeed) LaunchSpeed = speed;
        else if (initialSpeed > 0f) LaunchSpeed = Mathf.Min(initialSpeed, speed);
        else LaunchSpeed = Mathf.Clamp(path / Mathf.Max(.01f, Eta - advanceSeconds), .1f, speed);
        return true;
    }
}
