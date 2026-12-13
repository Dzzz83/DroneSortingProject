using System;
using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Legacy point executor, or opt-in ordered, expiring ROS-approved segments.</summary>
public class DroneCommandSubscriber : MonoBehaviour
{
    const int MaximumQueuedSegments = 8;
    const float MaximumQueuedDistance = .255f;
    const float MatchTolerance = .0002f;
    readonly Queue<Segment> pending = new Queue<Segment>();
    ROSConnection ros;
    WarehouseCourse course;
    bool trajectoryMode, requireRestart = true;
    int lastSequence;
    Vector3 queuedEnd;
    int chainDirection;
    bool explicitStop;
    float statusElapsed;
    string stopReason = "initial";
    float appliedDistance;

    [Serializable]
    class TrajectoryStatus
    {
        public string session;
        public int reset_sequence, sequence;
        public bool stopped;
        public long stamp_ms;
        public Vector3 position;
        public string stop_reason;
        public int queued_segments;
        public float remaining_distance, applied_distance, simulation_time;
    }

    [Serializable]
    class ApprovedCommand
    {
        public int reset_sequence, sequence;
        public bool stop, restart;
        public long issued_ms, expires_ms;
        public string session;
        public float speed;
        public Vector3 start, end; // ROS warehouse X/Y horizontal, Z vertical
    }

    struct Segment
    {
        public Vector3 End;
        public float Speed;
        public long ExpiryMs;
    }

    void Start()
    {
        course = GetComponent<WarehouseCourse>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<PointMsg>(DroneRosTopics.CommandPosition, ReceivePosition);
        ros.Subscribe<StringMsg>(DroneRosTopics.ApprovedTrajectory, ReceiveApprovedTrajectory);
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.TrajectoryStatus, queue_size: 1);
    }

    void ReceivePosition(PointMsg message)
    {
        // The old package and heuristic workflows retain immediate point commands.
        if (!enabled || trajectoryMode || KinematicSurround.Selected) return;
        Vector3 target = DroneRosFrames.FromRos(new Vector3((float)message.x, (float)message.y, (float)message.z));
        if (!Finite(target))
        {
            Debug.LogWarning("Ignored non-finite ROS position command.");
            return;
        }
        if (course != null) course.ObserveCommand(target);
        transform.position = target;
    }

    static bool Finite(Vector3 p) => float.IsFinite(p.x) && float.IsFinite(p.y) && float.IsFinite(p.z);
    static long NowMs() => DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();

    public static int AxialDirection(Vector3 delta)
    {
        if (!Finite(delta)) return 0;
        int direction = 0;
        for (int axis = 0; axis < 3; axis++)
        {
            if (delta[axis] == 0) continue;
            if (direction != 0) return 0;
            direction = delta[axis] > 0 ? axis + 1 : -(axis + 1);
        }
        return direction;
    }

    void ReceiveApprovedTrajectory(StringMsg message) => ApplyApprovedTrajectory(message.data, NowMs());

    public void ApplyApprovedTrajectory(string json, long now)
    {
        if (course == null) course = GetComponent<WarehouseCourse>();
        if (!enabled || course == null) return; // Opt-in: only the two-warehouse course.
        ApprovedCommand packet;
        try { packet = JsonUtility.FromJson<ApprovedCommand>(json); }
        catch (Exception) { StopTrajectory("malformed_packet"); return; }
        if (packet == null || packet.reset_sequence != course.ResetSequence || packet.sequence <= lastSequence)
            return; // Never replay a pre-reset or out-of-order command.
        int previousSequence = lastSequence;
        lastSequence = packet.sequence; // Rejections must also be visible to ROS recovery.
        if (packet.stop)
        {
            lastSequence = packet.sequence;
            StopTrajectory("requested_stop");
            if (KinematicSurround.FirstStop && TryGetComponent<KinematicSurround>(out var trial))
                trial.ConfirmStop();
            explicitStop = true;
            trajectoryMode = true;
            return;
        }
        Vector3 start = DroneRosFrames.FromRos(packet.start), end = DroneRosFrames.FromRos(packet.end);
        if (KinematicSurround.Selected && (packet.session != course.UnitySessionId ||
            !TryGetComponent<KinematicSurround>(out var surround) || !surround.Allows(end, packet.speed)))
        {
            StopTrajectory("surround_trial_limit");
            return;
        }
        if (!Finite(start) || !Finite(end) || !float.IsFinite(packet.speed) ||
            packet.speed <= 0f || packet.speed > 10f ||
            packet.issued_ms > now + 50 || now - packet.issued_ms > 500 ||
            packet.expires_ms <= now || packet.expires_ms - packet.issued_ms > 200 ||
            packet.expires_ms <= packet.issued_ms ||
            Vector3.Distance(start, end) < .000001f || Vector3.Distance(start, end) > .25001f ||
            course.CollisionObserved)
        {
            StopTrajectory("invalid_segment");
            return;
        }
        if (KinematicSurround.Selected)
        {
            int direction = AxialDirection(end - start);
            Vector3 anchor = packet.restart ? transform.position : queuedEnd;
            if (direction == 0 || !anchor.Equals(start) ||
                (packet.restart ? !explicitStop : direction != chainDirection))
            {
                StopTrajectory("invalid_axial_chain");
                return;
            }
            chainDirection = direction;
            explicitStop = false;
        }
        if (packet.restart)
        {
            // A restart is safe only after all previous motion was stopped and
            // ROS has re-anchored to the actual applied position from feedback.
            if (!requireRestart || pending.Count != 0 ||
                Vector3.Distance(transform.position, start) > MatchTolerance)
            {
                StopTrajectory("restart_anchor_mismatch");
                return;
            }
            lastSequence = packet.sequence;
            trajectoryMode = true;
            requireRestart = false;
            queuedEnd = start;
        }
        else if (requireRestart || packet.sequence != previousSequence + 1 ||
                 Vector3.Distance(queuedEnd, start) > .0002f)
        {
            StopTrajectory("sequence_or_connector_mismatch");
            return;
        }

        // Bound the sum of approved segments, not their straight-line shortcut.
        if (KinematicSurround.Selected && RemainingDistance() + Vector3.Distance(queuedEnd, end) > .02f)
        {
            StopTrajectory("surround_queue_limit");
            return;
        }
        if (pending.Count >= MaximumQueuedSegments || RemainingDistance() +
            Vector3.Distance(start, end) > MaximumQueuedDistance)
        {
            StopTrajectory("queue_limit");
            return;
        }
        pending.Enqueue(new Segment { End = end, Speed = packet.speed, ExpiryMs = packet.expires_ms });
        queuedEnd = end;
        lastSequence = packet.sequence;
    }

    float RemainingDistance()
    {
        Vector3 start = transform.position;
        float distance = 0;
        foreach (Segment segment in pending)
        {
            distance += Vector3.Distance(start, segment.End);
            start = segment.End;
        }
        return distance;
    }

    public string TrajectoryStatusJson(long now)
    {
        Vector3 p = transform.position;
        return JsonUtility.ToJson(new TrajectoryStatus {
            session = course.UnitySessionId,
            reset_sequence = course.ResetSequence, sequence = lastSequence,
            stopped = requireRestart, stamp_ms = now,
            stop_reason = requireRestart ? stopReason : "", queued_segments = pending.Count,
            remaining_distance = RemainingDistance(), applied_distance = appliedDistance,
            simulation_time = Time.time,
            position = new Vector3(p.x, p.z, p.y) });
    }

    void Update()
    {
        AdvanceTrajectory(Time.deltaTime, NowMs());
    }

    void LateUpdate()
    {
        statusElapsed += Time.unscaledDeltaTime;
        if (course != null && ros != null && statusElapsed >= .05f)
        {
            statusElapsed %= .05f;
            ros.Publish(DroneRosTopics.TrajectoryStatus, new StringMsg(TrajectoryStatusJson(NowMs())));
        }
    }

    public void AdvanceTrajectory(float deltaTime, long now)
    {
        if (!trajectoryMode || pending.Count == 0) return;
        if (course == null || course.CollisionObserved) { StopTrajectory("contact_or_missing_course"); return; }
        float frameTime = Mathf.Max(0f, deltaTime);
        while (pending.Count > 0 && frameTime > 0f)
        {
            Segment segment = pending.Peek();
            if (now >= segment.ExpiryMs) { StopTrajectory("segment_expired"); return; }
            Vector3 current = transform.position;
            float distance = Vector3.Distance(current, segment.End);
            if (distance == 0f) { pending.Dequeue(); continue; }
            float travel = Mathf.Min(distance, segment.Speed * frameTime);
            Vector3 next = Vector3.MoveTowards(current, segment.End, travel);
            // Sweep each actual movement before moving; stop on reported contact.
            if (KinematicSurround.Selected && (!TryGetComponent<KinematicSurround>(out var surround) ||
                !surround.Sweep(next)))
            {
                StopTrajectory("surround_sweep_blocked");
                return;
            }
            course.ObserveCommand(next);
            if (course.CollisionObserved) { StopTrajectory("contact_detected"); return; }
            transform.position = next;
            appliedDistance += Vector3.Distance(current, next);
            // A partial segment consumes this frame's whole budget. Returning
            // directly avoids repeatedly spending floating-point time residue.
            if (travel < distance) return;
            frameTime -= travel / segment.Speed;
            pending.Dequeue();
        }
    }

    void StopTrajectory(string reason)
    {
        explicitStop = false;
        chainDirection = 0;
        stopReason = reason;
        pending.Clear();
        requireRestart = true;
        queuedEnd = transform.position;
    }

    /// <summary>Called synchronously by the scene's physical reset.</summary>
    public void ResetForTrial()
    {
        StopTrajectory("course_reset");
        appliedDistance = 0;
        trajectoryMode = false;
        lastSequence = 0;
    }

    void OnDisable() => StopTrajectory("disabled");
}
