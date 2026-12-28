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
    public Vector3 travel = new Vector3(4f, 0f, 0f);
    [Min(.1f)] public float forkliftSpeed = 2.5f;
    [Tooltip("Quarter turn from -Z to +X before the straight crossing. Zero for straight travel.")]
    [Min(0)] public float turnRadius;
    [Tooltip("Reverse reach for a straight +X crossing, in metres.")]
    [Min(0)] public float reverseRange;
    bool reversing;
    float driveSpeed;
    [Min(.1f)] public float recheckSeconds = 4f;
    CrossingPrediction recheck;
    public CrossingPrediction prediction = new CrossingPrediction();
    [Min(0f)] public float holdSeconds = 5f;
    // Longitudinal traffic can park at the far end until course reset.
    public bool stopAtEnd;
    public Vector3 Velocity { get; private set; }
    public float EstimatedArrival => prediction.Eta;
    Vector3 visualStart, boxStart;
    Quaternion visualRotation, boxRotation;
    float progress, hold, angularSpeed;
    int phase, resetSequence;
    bool approached;
    float Arc => turnRadius * Mathf.PI * .5f;
    public float Length => reversing ? reverseRange : Arc + Mathf.Abs(travel.x - turnRadius);

    public Vector3 VelocityAt(Vector3 worldPoint) => isActiveAndEnabled
        ? Velocity + Vector3.Cross(Vector3.up * angularSpeed, worldPoint - collisionBox.bounds.center)
        : Vector3.zero;

    public Vector3 Offset(float distance, out Quaternion rotation)
    {
        rotation = Quaternion.identity;
        if (turnRadius <= 0f) return Vector3.right * ((reversing ? -1f : Mathf.Sign(travel.x)) * distance);
        float angle = Mathf.Min(distance / turnRadius, Mathf.PI * .5f);
        rotation = Quaternion.AngleAxis(-angle * Mathf.Rad2Deg, Vector3.up);
        return new Vector3(turnRadius * (1f - Mathf.Cos(angle)) + Mathf.Max(0f, distance - Arc),
                           0f, -turnRadius * Mathf.Sin(angle));
    }

    void Start()
    {
        if (!visual || !collisionBox || !views || !course || travel.sqrMagnitude < .01f)
        { Debug.LogError("Forklift: missing references or travel", this); enabled = false; return; }
        visualStart = visual.position;
        visualRotation = visual.rotation;
        boxRotation = collisionBox.transform.rotation;
        boxStart = collisionBox.transform.position;
        resetSequence = course.ResetSequence;
        ResetTraffic();
    }

    public void ResetTraffic()
    {
        recheck = null;
        reversing = false;
        approached = false;
        phase = 0; progress = hold = angularSpeed = 0f;
        prediction.Reset();
        Apply(0f); Velocity = Vector3.zero;
    }

    void Apply(float distance)
    {
        Vector3 center = boxStart + Offset(distance, out var rotation);
        visual.SetPositionAndRotation(center + rotation * (visualStart - boxStart), rotation * visualRotation);
        collisionBox.transform.SetPositionAndRotation(center, rotation * boxRotation);
        Physics.SyncTransforms();
    }

    bool SampleApproach(CrossingPrediction estimate, float dt) =>
        estimate.Due(views.drone, dt, boxStart, boxStart.x + travel.x, boxStart.z - turnRadius,
            forkliftSpeed, turnRadius, collisionBox.bounds.extents.x,
            turnRadius == 0f && travel.x > 0f ? reverseRange : 0f);

    void AdjustSpeed(float dt)
    {
        if (!SampleApproach(recheck, dt) || recheck.Eta > recheckSeconds) return;
        var estimate = recheck;
        recheck = null;
        // Stay on the committed path, including the remaining part of the turn.
        float direction = reversing ? -1f : Mathf.Sign(travel.x);
        float straight = direction * (estimate.CrossingX - (boxStart.x + turnRadius));
        float remaining = Arc + straight - progress;
        float seconds = estimate.Eta - prediction.advanceSeconds;
        if (straight < 0f || remaining <= 0f || seconds <= 0f) return;
        float previousSpeed = driveSpeed;
        driveSpeed = Mathf.Clamp(remaining / seconds, .1f, forkliftSpeed);
        Debug.Log($"FORKLIFT_RECHECK eta={estimate.Eta:F2} x={estimate.CrossingX:F2} speed={previousSpeed:F2}->{driveSpeed:F2} obstacle={name}", this);
    }

    void FixedUpdate()
    {
        Velocity = Vector3.zero;
        angularSpeed = 0f;
        if (course.ResetSequence != resetSequence)
        { resetSequence = course.ResetSequence; ResetTraffic(); }
        if (mode == TrafficMode.Parked)
        { if (phase != 0) ResetTraffic(); return; }
        float dt = Time.fixedDeltaTime;
        if (phase == 0)
        {
            Transform drone = views.drone;
            bool due = SampleApproach(prediction, dt);
            if (mode == TrafficMode.AfterPass)
            {
                if (!drone || !drone.gameObject.activeInHierarchy || prediction.Speed == 0f)
                { approached = false; return; }
                if (drone.position.z < boxStart.z) approached = true;
                due = approached && drone.position.z > boxStart.z + collisionBox.bounds.extents.z + 3f;
            }
            if (!due) return;
            reversing = mode == TrafficMode.Approach && reverseRange > 0f && turnRadius == 0f &&
                        travel.x > 0f && prediction.CrossingX < boxStart.x;
            driveSpeed = mode == TrafficMode.Approach ? prediction.LaunchSpeed : forkliftSpeed;
            if (mode == TrafficMode.Approach && EstimatedArrival > recheckSeconds)
                recheck = prediction.ContinueTracking();
            phase = 1;
            Debug.Log($"FORKLIFT_START t={Time.time:F2} eta={EstimatedArrival:F2} x={prediction.CrossingX:F2} obstacle={name}", this);
        }
        else if (phase == 1 && recheck != null) AdjustSpeed(dt);
        float old = progress;
        if (phase == 1)
        {
            progress = Mathf.MoveTowards(progress, Length, dt * driveSpeed);
            if (progress >= Length)
            {
                if (stopAtEnd) { phase = 4; Debug.Log($"FORKLIFT_COMPLETE obstacle={name}", this); }
                else { phase = 2; hold = holdSeconds; Debug.Log($"FORKLIFT_HOLD obstacle={name}", this); }
            }
        }
        else if (phase == 2)
        { hold -= dt; if (hold <= 0f) phase = 3; }
        else if (phase == 3)
        {
            progress = Mathf.MoveTowards(progress, 0f, dt * forkliftSpeed);
            if (progress <= 0f) { phase = 4; Debug.Log($"FORKLIFT_COMPLETE obstacle={name}", this); }
        }
        if (progress == old) return;
        Vector3 previous = collisionBox.transform.position;
        Apply(progress);
        Velocity = (collisionBox.transform.position - previous) / dt;
        if (turnRadius > 0f)
            angularSpeed = (Mathf.Min(old, Arc) - Mathf.Min(progress, Arc)) / (turnRadius * dt);
    }

    void OnDisable() { Velocity = Vector3.zero; angularSpeed = 0f; }

    void OnDrawGizmosSelected()
    {
        if (!collisionBox) return;
        Vector3 start = Application.isPlaying ? boxStart : collisionBox.bounds.center;
        Gizmos.color = Color.yellow;
        if (reverseRange > 0f) Gizmos.DrawLine(start, start + Vector3.left * reverseRange);
        Vector3 last = start;
        for (int i = 1; i <= 32; i++)
        {
            Vector3 next = start + Offset(Length * i / 32f, out _);
            Gizmos.DrawLine(last, next);
            last = next;
        }
    }
}
