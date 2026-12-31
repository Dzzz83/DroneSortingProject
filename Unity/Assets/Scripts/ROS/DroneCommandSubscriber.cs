using System;
using System.Collections.Generic;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Sole kinematic executor for ordered, expiring ROS-approved segments.
/// Segments flagged "steering" may run level in any horizontal
/// direction; a steering chain and an axial chain never join without a confirmed stop.</summary>
public class DroneCommandSubscriber : MonoBehaviour
{
    const int MaximumQueuedSegments = 8;
    const float MaximumQueuedDistance = .25f;
    const float MatchTolerance = .0002f;
    const int EmergencyChain = 101; // Any 3D direction, isolated by explicit STOP.
    const int SteeringChain = 100; // chainDirection marker; axial directions are +-1..3
    readonly Queue<Segment> pending = new Queue<Segment>();
    ROSConnection ros;
    WarehouseCourse course;
    bool requireRestart = true;
    int lastSequence;
    Vector3 queuedEnd;
    int chainDirection;
    bool explicitStop;
    float statusElapsed;
    string stopReason = "initial";
    float appliedDistance;
    float actualSpeed;
    float lastEndSpeed;
    string chainProfile;
    int starvationCount;
    int rejectionCount;
    Rejection firstRejection;
    // The Editor drains events independently of the latest STOP acknowledgement.
    public event Action<Rejection> Rejected;

    [Serializable]
    public class Rejection
    {
        public string session, reason;
        public int reset_sequence, sequence, queued_segments;
        public long issued_ms, received_ms, rejected_ms, expires_ms;
        public float queued_seconds;
    }

    bool finalPieceQueued;
    float chainSpeed;
    bool dynamicChain;

    [Serializable]
    class TrajectoryStatus
    {
        public string session;
        public int reset_sequence, sequence;
        public bool stopped;
        public bool shared_motion_v1 = true;
        public bool constant_chain_v1 = true;
        public long stamp_ms;
        public Vector3 position;
        public string stop_reason;
        public string supported_profile = "linear_speed_v1";
        public int queued_segments;
        public float remaining_distance, applied_distance, simulation_time, actual_speed;
        public int starvation_count, rejection_count, first_rejected_sequence;
        public string first_rejection_reason;
    }

    [Serializable]
    class ApprovedCommand
    {
        public int reset_sequence, sequence;
        public bool stop, restart, steering, finish, dynamic, emergency;
        public long issued_ms, expires_ms;
        public string session;
        public float speed;
        public string profile;
        public float duration, start_speed, end_speed, maximum_speed;
        public Vector3 start, end; // ROS warehouse X/Y horizontal, Z vertical
    }

    class Segment
    {
        public Vector3 Start, End;
        public float Duration, Elapsed, StartSpeed, EndSpeed;
        public float Speed;
        public int Sequence;
        public long IssuedMs, ExpiryMs, ReceivedMs;
        public bool Finish;
    }

    void Start()
    {
        course = GetComponent<WarehouseCourse>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(DroneRosTopics.ApprovedTrajectory, ReceiveApprovedTrajectory);
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.TrajectoryStatus, queue_size: 1);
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

    /// <summary>Level, constant-speed segments only; Unity Y is vertical.</summary>
    static int SteeringDirection(Vector3 start, Vector3 end, string profile)
    {
        if (!string.IsNullOrEmpty(profile) || start.y != end.y) return 0;
        Vector3 delta = end - start;
        delta.y = 0f;
        return delta.sqrMagnitude > 0f ? SteeringChain : 0;
    }

    void ReceiveApprovedTrajectory(StringMsg message) => ApplyApprovedTrajectory(message.data, NowMs());

    void Reject(string reason, long now, ApprovedCommand packet = null, Segment segment = null)
    {
        var failure = new Rejection {
            session = course.UnitySessionId, reset_sequence = course.ResetSequence,
            sequence = segment?.Sequence ?? packet?.sequence ?? 0, reason = reason,
            issued_ms = segment?.IssuedMs ?? packet?.issued_ms ?? 0,
            expires_ms = segment?.ExpiryMs ?? packet?.expires_ms ?? 0,
            received_ms = segment?.ReceivedMs ?? now, rejected_ms = now,
            queued_segments = pending.Count, queued_seconds = RemainingSeconds()
        };
        rejectionCount++;
        firstRejection ??= failure;
        StopTrajectory(reason);
        Rejected?.Invoke(failure);
    }

    public void ApplyApprovedTrajectory(string json, long now)
    {
        if (course == null) course = GetComponent<WarehouseCourse>();
        if (!enabled || course == null) return; // Opt-in: only the two-warehouse course.
        ApprovedCommand packet;
        try { packet = JsonUtility.FromJson<ApprovedCommand>(json); }
        catch (Exception) { Reject("malformed_packet", now); return; }
        if (packet == null || packet.reset_sequence != course.ResetSequence || packet.sequence <= lastSequence ||
            packet.session != course.UnitySessionId)
            return; // Never replay a pre-reset or out-of-order command.
        int previousSequence = lastSequence;
        lastSequence = packet.sequence; // Rejections must also be visible to ROS recovery.
        if (packet.stop)
        {
            lastSequence = packet.sequence;
            StopTrajectory("requested_stop");
            explicitStop = true;
            return;
        }
        Vector3 start = DroneRosFrames.FromRos(packet.start), end = DroneRosFrames.FromRos(packet.end);
        if (!Finite(start) || !Finite(end) || !float.IsFinite(packet.speed) ||
            packet.speed <= 0f || packet.speed > 10f ||
            packet.issued_ms > now + 50 || now - packet.issued_ms > 500 ||
            packet.expires_ms <= now || packet.expires_ms - packet.issued_ms > 200 ||
            packet.expires_ms <= packet.issued_ms ||
            Vector3.Distance(start, end) < .000001f || Vector3.Distance(start, end) > .25001f ||
            course.CollisionObserved)
        {
            Reject("invalid_segment", now, packet);
            return;
        }
        if ((packet.dynamic || packet.emergency) &&
            (!string.IsNullOrEmpty(packet.profile) || (packet.emergency && packet.steering) ||
             packet.speed > 2f || RemainingSeconds() + Vector3.Distance(start, end) / packet.speed >
             (packet.expires_ms - now) / 1000f + .0001f))
        {
            Reject("invalid_shared_motion", now, packet);
            return;
        }
        int direction = packet.emergency ? EmergencyChain :
            packet.steering ? SteeringDirection(start, end, packet.profile) : AxialDirection(end - start);
        Vector3 anchor = packet.restart ? transform.position : queuedEnd;
        if (finalPieceQueued || direction == 0 || !anchor.Equals(start) ||
            (packet.restart ? !explicitStop : direction != chainDirection))
        {
            Reject("invalid_chain", now, packet);
            return;
        }
        chainDirection = direction;
        explicitStop = false;
        if (packet.restart)
        {
            // A restart is safe only after all previous motion was stopped and
            // ROS has re-anchored to the actual applied position from feedback.
            if (!requireRestart || pending.Count != 0 ||
                Vector3.Distance(transform.position, start) > MatchTolerance)
            {
                Reject("restart_anchor_mismatch", now, packet);
                return;
            }
            lastSequence = packet.sequence;
            requireRestart = false;
            queuedEnd = start;
        }
        else if (requireRestart || packet.sequence != previousSequence + 1 ||
                 Vector3.Distance(queuedEnd, start) > .0002f)
        {
            Reject("sequence_or_connector_mismatch", now, packet);
            return;
        }

        // Bound the sum of approved segments, not their straight-line shortcut.
        if (pending.Count >= MaximumQueuedSegments || RemainingDistance() +
            Vector3.Distance(start, end) > MaximumQueuedDistance)
        {
            Reject("queue_limit", now, packet);
            return;
        }
        if (!packet.restart && (packet.profile != chainProfile || packet.dynamic != dynamicChain))
        {
            Reject("profile_changed_without_stop", now, packet);
            return;
        }
        if (!string.IsNullOrEmpty(packet.profile))
        {
            float distance = Vector3.Distance(start, end);
            float expected = (packet.start_speed + packet.end_speed) * packet.duration * .5f;
            float slope = (packet.end_speed - packet.start_speed) / packet.duration;
            if (packet.profile != "linear_speed_v1" ||
                !float.IsFinite(packet.duration) || packet.duration <= 0f || packet.duration > .081f ||
                !float.IsFinite(packet.maximum_speed) || packet.maximum_speed <= 0f || packet.maximum_speed > 2f ||
                !float.IsFinite(packet.start_speed) || !float.IsFinite(packet.end_speed) ||
                packet.start_speed < 0f || packet.end_speed < 0f ||
                Mathf.Max(packet.start_speed, packet.end_speed) > packet.maximum_speed + .00001f ||
                Mathf.Abs(packet.start_speed - (packet.restart ? 0f : lastEndSpeed)) > .0001f ||
                slope < -1.501f || slope > 1.001f || Mathf.Abs(expected - distance) > .00002f)
            {
                Reject("invalid_speed_profile", now, packet);
                return;
            }
        }
        else if (packet.speed > 2f || (!packet.restart && !packet.dynamic && packet.speed != chainSpeed))
        {
            Reject("invalid_constant_speed", now, packet);
            return;
        }
        dynamicChain = packet.dynamic;
        chainSpeed = packet.speed;
        finalPieceQueued = packet.finish;
        chainProfile = packet.profile;
        lastEndSpeed = packet.end_speed;
        pending.Enqueue(new Segment { Start = start, End = end, Speed = packet.speed,
            Duration = string.IsNullOrEmpty(packet.profile) ? 0f : packet.duration, StartSpeed = packet.start_speed, EndSpeed = packet.end_speed,
            Sequence = packet.sequence, IssuedMs = packet.issued_ms,
            ExpiryMs = packet.expires_ms, ReceivedMs = now, Finish = packet.finish });
        queuedEnd = end;
        lastSequence = packet.sequence;
    }

    float RemainingSeconds()
    {
        Vector3 start = transform.position;
        float seconds = 0f;
        foreach (Segment segment in pending)
        {
            seconds += Vector3.Distance(start, segment.End) / segment.Speed;
            start = segment.End;
        }
        return seconds;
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
            simulation_time = Time.time, actual_speed = actualSpeed, starvation_count = starvationCount,
            rejection_count = rejectionCount,
            first_rejected_sequence = firstRejection?.sequence ?? 0,
            first_rejection_reason = firstRejection?.reason ?? "",
            position = new Vector3(p.x, p.z, p.y) });
    }

    void Update()
    {
        AdvanceTrajectory(Time.deltaTime, NowMs());
    }

    void LateUpdate()
    {
        statusElapsed += Time.unscaledDeltaTime;
        if (course != null && ros != null && statusElapsed >= .01f)
        {
            statusElapsed %= .01f;
            ros.Publish(DroneRosTopics.TrajectoryStatus, new StringMsg(TrajectoryStatusJson(NowMs())));
        }
    }

    public void AdvanceTrajectory(float deltaTime, long now)
    {
        if (pending.Count == 0) return;
        if (course == null || course.CollisionObserved) { StopTrajectory("contact_or_missing_course"); return; }
        float frameTime = Mathf.Max(0f, deltaTime);
        while (pending.Count > 0 && frameTime > 0f)
        {
            Segment segment = pending.Peek();
            // A frame's delta includes time before this packet arrived. Never
            // spend that historical time executing newly received movement.
            frameTime = Mathf.Min(frameTime, Mathf.Max(0f, (now - segment.ReceivedMs) / 1000f));
            if (frameTime <= 0f) return;
            if (now >= segment.ExpiryMs) { Reject("segment_expired", now, segment: segment); return; }
            Vector3 current = transform.position;
            float distance = Vector3.Distance(current, segment.End);
            if (distance == 0f && segment.Duration <= 0f) { pending.Dequeue(); continue; }
            float consumed = frameTime;
            Vector3 next;
            if (segment.Duration > 0f)
            {
                consumed = Mathf.Min(frameTime, segment.Duration - segment.Elapsed);
                segment.Elapsed += consumed;
                float acceleration = (segment.EndSpeed - segment.StartSpeed) / segment.Duration;
                float travelled = segment.StartSpeed * segment.Elapsed + .5f * acceleration * segment.Elapsed * segment.Elapsed;
                float total = (segment.StartSpeed + segment.EndSpeed) * segment.Duration * .5f;
                next = segment.Elapsed >= segment.Duration ? segment.End :
                    Vector3.Lerp(segment.Start, segment.End, Mathf.Clamp01(travelled / total));
                actualSpeed = segment.StartSpeed + acceleration * segment.Elapsed;
            }
            else
            {
                consumed = Mathf.Min(frameTime, distance / segment.Speed);
                next = consumed >= distance / segment.Speed ? segment.End :
                    Vector3.MoveTowards(current, segment.End, segment.Speed * consumed);
                actualSpeed = segment.Speed;
            }
            // Sweep each actual movement before moving; stop on reported contact.
            course.ObserveCommand(next);
            if (course.CollisionObserved) { Reject("contact_detected", now, segment: segment); return; }
            transform.position = next;
            appliedDistance += Vector3.Distance(current, next);
            // A partial segment consumes this frame's whole budget. Returning
            // directly avoids repeatedly spending floating-point time residue.
            if (segment.Duration > 0f ? segment.Elapsed < segment.Duration : !next.Equals(segment.End)) return;
            if (segment.Duration > 0f) actualSpeed = segment.EndSpeed;
            frameTime -= consumed;
            pending.Dequeue();
            if (segment.Finish)
            {
                StopTrajectory("chain_complete");
                return;
            }
        }
        if (pending.Count == 0 && actualSpeed > 0f)
        {
            starvationCount++;
            StopTrajectory("command_starvation");
        }
    }

    void StopTrajectory(string reason)
    {
        actualSpeed = 0f;
        lastEndSpeed = 0f;
        chainProfile = null;
        finalPieceQueued = false;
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
        starvationCount = 0;
        rejectionCount = 0;
        firstRejection = null;
        appliedDistance = 0;
        lastSequence = 0;
    }

    void OnDisable() => StopTrajectory("disabled");
}
