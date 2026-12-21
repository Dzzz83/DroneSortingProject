using UnityEngine;

/// <summary>One-shot yard traffic fixture. Never commands the drone.</summary>
public sealed class DynamicForklift : MonoBehaviour, IObstacleVelocity
{
    public enum TrafficMode { Parked, Approach, AfterPass }
    public TrafficMode mode = TrafficMode.Approach;
    public Transform visual;
    public BoxCollider collisionBox;
    public WarehouseCourse course;
    public WarehouseCourseViews views;
    public Vector3 travel = new Vector3(-10f, 0f, 0f);
    [Min(.1f)] public float forkliftSpeed = 1.5f;
    [Min(0f)] public float reactionLead = 2.5f;
    [Min(.1f)] public float maximumTriggerDistance = 15f;
    [Min(.1f)] public float minimumTriggerDistance = 2f;
    [Min(0f)] public float holdSeconds = 5f;
    // Longitudinal traffic can park at the far end until course reset.
    public bool stopAtEnd;
    public Vector3 Velocity { get; private set; }
    public float ApproachSpeed { get; private set; }
    public float EstimatedArrival { get; private set; }
    Vector3 visualStart, boxStart, previousDrone;
    Transform tracked;
    float progress, hold;
    int phase, resetSequence;
    bool sampled, armed;

    // The controller lives on the collision object so static yard siblings
    // cannot inherit its velocity through the sensor's parent lookup.
    public Vector3 VelocityAt(Vector3 worldPoint) => isActiveAndEnabled ? Velocity : Vector3.zero;

    void Start()
    {
        if (!visual || !collisionBox || !views || !course || travel.sqrMagnitude < .01f)
        { Debug.LogError("Forklift: missing references or travel", this); enabled = false; return; }
        visualStart = visual.position;
        boxStart = collisionBox.transform.position;
        resetSequence = course.ResetSequence;
        ResetTraffic();
    }

    public void ResetTraffic()
    {
        phase = 0; progress = hold = ApproachSpeed = 0f;
        EstimatedArrival = float.PositiveInfinity;
        tracked = null; sampled = armed = false;
        Apply(0f); Velocity = Vector3.zero;
    }

    void Apply(float fraction)
    {
        visual.position = visualStart + travel * fraction;
        collisionBox.transform.position = boxStart + travel * fraction;
        Physics.SyncTransforms();
    }

    void FixedUpdate()
    {
        Velocity = Vector3.zero;
        if (course.ResetSequence != resetSequence)
        { resetSequence = course.ResetSequence; ResetTraffic(); }
        if (mode == TrafficMode.Parked)
        { if (phase != 0) ResetTraffic(); return; }
        Transform drone = views.drone; // Existing camera target is redirected to PPO Drone in demo mode.
        if (!drone || !drone.gameObject.activeInHierarchy) return;
        Vector3 p = drone.position;
        float dt = Time.fixedDeltaTime;
        if (tracked != drone) { tracked = drone; sampled = false; armed = false; }
        if (!sampled) { previousDrone = p; sampled = true; return; }
        Vector3 delta = p - previousDrone;
        previousDrone = p;
        // Ignore demo teleport/recovery jumps, not normal flight.
        if (delta.magnitude > 1f) { ApproachSpeed = 0f; armed = false; return; }
        float forward = delta.z / dt;
        ApproachSpeed = Mathf.Lerp(ApproachSpeed, forward, 1f - Mathf.Exp(-dt / .35f));
        float distance = collisionBox.bounds.center.z - p.z;
        float duration = travel.magnitude / Mathf.Max(.1f, forkliftSpeed);
        EstimatedArrival = ApproachSpeed > .05f ? distance / ApproachSpeed : float.PositiveInfinity;
        if (distance > 0f && distance <= maximumTriggerDistance && forward > .02f) armed = true;
        if (phase == 0 && armed)
        {
            bool trigger = mode == TrafficMode.Approach
                ? distance > 0f && distance <= maximumTriggerDistance && forward > .02f &&
                  (EstimatedArrival <= duration * .5f + reactionLead || distance <= minimumTriggerDistance)
                : distance < -(collisionBox.bounds.extents.z + 3f) && forward > .02f;
            if (trigger)
            {
                phase = 1;
                Debug.Log($"FORKLIFT_START t={Time.time:F2} droneZ={p.z:F2} approach={ApproachSpeed:F2} eta={EstimatedArrival:F2} mode={mode} obstacle={name}", this);
            }
        }
        float old = progress;
        if (phase == 1)
        {
            progress = Mathf.MoveTowards(progress, 1f, dt / duration);
            if (progress >= 1f)
            {
                if (stopAtEnd) { phase = 4; Debug.Log($"FORKLIFT_COMPLETE obstacle={name}", this); }
                else { phase = 2; hold = holdSeconds; Debug.Log($"FORKLIFT_HOLD obstacle={name}", this); }
            }
        }
        else if (phase == 2)
        { hold -= dt; if (hold <= 0f) phase = 3; }
        else if (phase == 3)
        {
            progress = Mathf.MoveTowards(progress, 0f, dt / duration);
            if (progress <= 0f) { phase = 4; Debug.Log($"FORKLIFT_COMPLETE obstacle={name}", this); }
        }
        Velocity = travel * ((progress - old) / dt);
        if (progress != old) Apply(progress);
    }

    void OnDisable() => Velocity = Vector3.zero;

    void OnDrawGizmosSelected()
    {
        if (!collisionBox) return;
        Vector3 start = Application.isPlaying ? boxStart : collisionBox.bounds.center;
        Gizmos.color = Color.yellow;
        Gizmos.DrawLine(start, start + travel);
        Gizmos.DrawWireCube(start + travel, collisionBox.bounds.size);
    }
}
