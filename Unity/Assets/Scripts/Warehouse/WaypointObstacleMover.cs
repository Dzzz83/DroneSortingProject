using System;
using UnityEngine;

/// <summary>Translates scene obstacles along world-space waypoints without rotating them.
/// LateUpdate sensing observes this Update's instantaneous velocity, including pauses/turns.</summary>
public sealed class WaypointObstacleMover : MonoBehaviour, IObstacleVelocity
{
    public Transform[] waypoints = Array.Empty<Transform>();
    [Min(0f)] public float speed = 1f;
    [Min(0f)] public float pauseSeconds = 1f;
    public bool loop = true;
    int target;
    float pauseRemaining;
    Vector3 velocity;
    bool finished;

    public Vector3 VelocityAt(Vector3 worldPoint) => enabled ? velocity : Vector3.zero;

    void OnEnable()
    {
        target = 0;
        pauseRemaining = 0f;
        velocity = Vector3.zero;
        finished = false;
    }

    void Update() => Advance(Time.deltaTime);

    public void Advance(float seconds)
    {
        if (!float.IsFinite(seconds) || seconds < 0f || !float.IsFinite(speed) || speed < 0f ||
            !float.IsFinite(pauseSeconds) || pauseSeconds < 0f)
            throw new InvalidOperationException("Mover timing and speed must be finite and nonnegative.");
        velocity = Vector3.zero;
        if (!enabled || finished || waypoints.Length == 0 || speed == 0f) return;
        if (pauseRemaining > 0f)
        {
            pauseRemaining = Mathf.Max(0f, pauseRemaining - seconds);
            return;
        }
        if (waypoints[target] == null || waypoints[target].IsChildOf(transform))
            throw new InvalidOperationException("Waypoints must exist outside the moving hierarchy.");
        Vector3 delta = waypoints[target].position - transform.position;
        float distance = delta.magnitude;
        if (distance <= speed * seconds)
        {
            transform.position = waypoints[target].position;
            target++;
            if (target == waypoints.Length)
            {
                target = 0;
                finished = !loop;
            }
            pauseRemaining = pauseSeconds;
            // Stops at the waypoint for this frame; never averages a turn across samples.
            return;
        }
        velocity = delta / distance * speed;
        transform.position += velocity * seconds;
    }

    void OnDisable() => velocity = Vector3.zero;
}
