using System;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Versioned, expiring bench intent. Local stabilization survives transport loss.</summary>
[RequireComponent(typeof(PhysicsFlightController))]
public sealed class PhysicsFlightBridge : MonoBehaviour
{
    [Serializable] public class Command
    {
        public int schema_version, reset_sequence, sequence;
        public string unity_session_id, mode;
        public double issued_utc_s, expires_utc_s;
        public int restart_stop_sequence, stop_sequence;
        // Fixed-length arrays make missing vector components detectable by JsonUtility.
        public float[] target, velocity, heading;
    }
    [Serializable] public class Sample
    {
        public int schema_version = 1, reset_sequence, accepted_sequence, stop_sequence;
        public string unity_session_id, state, reason, mode;
        public bool stopped;
        public double stamp_utc_s, simulation_time_s;
        public Vector3 position, linear_velocity, angular_velocity, target;
        public Quaternion orientation;
        public float[] motor_speeds;
    }
    PhysicsFlightController flight;
    ROSConnection ros;
    WarehouseCourse course;
    string session;
    int reset, acceptedSequence, stopSequence;
    double expiry, nextPublish;
    bool requireRestart = true;
    bool holdOnly;
    Vector3 origin;
    public string Session => course != null ? course.UnitySessionId : session;
    public int ResetSequence => course != null ? course.ResetSequence : reset;

    void Awake()
        => Initialize();

    public void Initialize()
    {
        if (flight != null) return;
        flight = GetComponent<PhysicsFlightController>();
        course = GetComponent<WarehouseCourse>();
        holdOnly = PhysicsFlightProfile.WarehouseHold;
        session = Guid.NewGuid().ToString("N");
        origin = transform.position;
    }

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.Subscribe<StringMsg>(DroneRosTopics.FlightCommand, message => Receive(message.data, DroneTelemetryPublisher.UtcSeconds()));
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.FlightState, queue_size: 1);
    }

    public void ResetProtocol()
    {
        reset++;
        acceptedSequence = stopSequence = 0;
        expiry = 0;
        requireRestart = true;
        origin = transform.position;
    }

    public void Receive(string json, double now)
    {
        Initialize();
        Command command;
        try { command = JsonUtility.FromJson<Command>(json); }
        catch (Exception) { Stop("malformed_command"); return; }
        if (command == null) { Stop("malformed_command"); return; }
        // Packets from previous identities or older sequences never cancel new work.
        if (command.unity_session_id != Session || command.reset_sequence != ResetSequence || command.sequence <= acceptedSequence) return;
        acceptedSequence = command.sequence;
        if (command.schema_version != 1 || !double.IsFinite(command.issued_utc_s) || !double.IsFinite(command.expires_utc_s) ||
            command.issued_utc_s > now + .05 || command.issued_utc_s < now - .5 ||
            command.expires_utc_s <= now || command.expires_utc_s <= command.issued_utc_s ||
            command.expires_utc_s - command.issued_utc_s > .200001 ||
            !ValidVector(command.heading) || !ValidVector(command.target) || !ValidVector(command.velocity) ||
            Mathf.Abs(command.heading[2]) > .0001f || Mathf.Abs(Vector(command.heading).magnitude - 1) > .001f)
        { Stop("invalid_command"); return; }
        Vector3 target = DroneRosFrames.FromRos(Vector(command.target)), velocity = DroneRosFrames.FromRos(Vector(command.velocity));
        if ((target - origin).magnitude > 20 || Vector3.ProjectOnPlane(velocity, Vector3.up).magnitude > flight.Settings.horizontalSpeed + .0001f ||
            Mathf.Abs(velocity.y) > flight.Settings.verticalSpeed + .0001f)
        { Stop("bench_limits"); return; }
        if (command.mode == "HOLD")
        {
            if (command.stop_sequence <= 0 || command.stop_sequence > command.sequence)
            { Stop("invalid_stop_identity"); return; }
            stopSequence = command.stop_sequence;
            requireRestart = true;
            flight.Brake("requested_stop");
            expiry = command.expires_utc_s;
            return;
        }
        if (holdOnly) { Stop("warehouse_hold_only"); return; }
        if (flight.State == "FAULT") return;
        if (requireRestart && (!flight.Stopped || command.restart_stop_sequence != stopSequence || stopSequence == 0)) return;
        // Refreshing YAW must preserve the existing translation hold anchor.
        if (command.mode == "YAW" && flight.Mode == "YAW" && flight.State == "TRACKING")
        {
            if (Vector3.Angle(DroneRosFrames.FromRos(Vector(command.heading)), flight.Heading) > .01f)
            { Stop("yaw_target_change_requires_stop"); return; }
            expiry = command.expires_utc_s;
            return;
        }
        if (!flight.SetIntent(command.mode, target, velocity, DroneRosFrames.FromRos(Vector(command.heading))))
        { Stop("intent_rejected"); return; }
        requireRestart = false;
        expiry = command.expires_utc_s;
    }

    void Stop(string reason)
    {
        if (!requireRestart || stopSequence == 0) stopSequence = acceptedSequence;
        requireRestart = true;
        flight.Brake(reason);
    }

    void Update()
    {
        if (!flight.Initialized) return;
        double now = DroneTelemetryPublisher.UtcSeconds();
        CheckAuthorization(now);
        if (now < nextPublish || ros == null) return;
        nextPublish = now + .05;
        ros.Publish(DroneRosTopics.FlightState, new StringMsg(JsonUtility.ToJson(Capture(now))));
    }

    static Vector3 Vector(float[] values) => new Vector3(values[0], values[1], values[2]);
    static bool ValidVector(float[] values) => values != null && values.Length == 3 && FlightMath.Finite(Vector(values));

    public void CheckAuthorization(double now)
    {
        Initialize();
        if (!requireRestart && now >= expiry) Stop("command_expired");
        if ((flight.Body.position - origin).magnitude > 25) flight.Fault("bench_boundary");
    }

    public Sample Capture(double now)
    {
        Initialize();
        return new Sample {
            unity_session_id = Session, reset_sequence = ResetSequence, accepted_sequence = acceptedSequence,
            stop_sequence = stopSequence, stopped = requireRestart && flight.Stopped,
            state = flight.State, reason = flight.Reason, mode = flight.Mode,
            stamp_utc_s = now, simulation_time_s = Time.timeAsDouble,
            position = DroneRosFrames.ToRosWorld(flight.Body.position), orientation = DroneRosFrames.ToRosBodyRotation(flight.Body.rotation),
            linear_velocity = DroneRosFrames.ToRosWorld(flight.Body.linearVelocity), angular_velocity = DroneRosFrames.ToRosAngular(flight.Body.angularVelocity),
            target = DroneRosFrames.ToRosWorld(flight.Target), motor_speeds = (float[])flight.MotorSpeeds.Clone()
        };
    }
}
