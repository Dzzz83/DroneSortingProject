using System;
using System.IO;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Saved-start, unloaded acquisition for stationary and bounded first-stop trials.</summary>
public sealed class KinematicSurround : MonoBehaviour
{
    static readonly string Profile = Environment.GetEnvironmentVariable("DRONE_FLIGHT_PROFILE");
    public static bool FirstStop => Profile == "kinematic_first_stop";
    public static bool Selected => FirstStop || Profile == "kinematic_surround";
    public BoxCollider Gripper { get; private set; }
    const string PackageView = "package-view";
    readonly RenderedCaptureScheduler scheduler = new RenderedCaptureScheduler();
    WarehouseCourse course;
    StudySensorRig.Configuration configuration;
    StudySensorRig rig;
    StudyCapturePublisher publisher;
    StudyGeometryAudit.Assembly assembly;
    double[] nextCapture;
    double nextSetup;
    int nextSource;
    bool secondStop;
    bool observationAccess;
    double stoppedAt = double.PositiveInfinity;

    void Awake()
    {
        foreach (var sensor in GetComponents<MonoBehaviour>())
            if (sensor is DroneCameraPublisher || sensor is ForwardObstacleCamera || sensor is FixedLidar ||
                sensor is DroneObstacleSensorPublisher || sensor is HardcodedWarehouseFlight)
                sensor.enabled = false;
    }

    void Start()
    {
        course = GetComponent<WarehouseCourse>();
        secondStop = FirstStop && Environment.GetEnvironmentVariable("DRONE_SECOND_STOP") == "1";
        observationAccess = FirstStop && Environment.GetEnvironmentVariable("DRONE_OBSERVATION_ACCESS") == "1";
        if (observationAccess && secondStop)
            throw new InvalidOperationException("Choose one bounded course trial.");
        if (PhysicsFlightProfile.Selected || GetComponent<PhysicsFlightController>() != null)
            throw new InvalidOperationException("Conflicting course flight profiles.");
        var settings = Resources.Load<FlightSettings>("ReferenceFlight");
        settings.Validate();
        FlightGeometry.AddRotorRegions(transform, settings);
        Gripper = FlightGeometry.AddFittingRegions(transform, course.drone);
        var path = Path.Combine(Application.dataPath, "../../ROS1/package/config/sensor_study/warehouse-corners-v10.json");
        byte[] bytes = File.ReadAllBytes(path);
        configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(System.Text.Encoding.UTF8.GetString(bytes));
        rig = new StudySensorRig(configuration, course.drone);
        if (FirstStop)
        {
            rig.ConfigureDepthOnlyViews(PackageView);
            // Keep a normal Game camera render for HDRP acquisition. The yard
            // overview otherwise renders the entire course between camera pairs.
            var spectator = FindAnyObjectByType<WarehouseCourseViews>();
            if (spectator != null)
            {
                spectator.ConfigureRecordingRendering();
                spectator.SelectView(1);
                spectator.GetComponent<Camera>().farClipPlane = 25f;
            }
        }
        nextCapture = new double[configuration.sources.Length];
        publisher = new StudyCapturePublisher(ROSConnection.GetOrCreateInstance(), bytes, nextCapture.Length, PackageView);
    }

    void LateUpdate()
    {
        if (publisher == null || scheduler.IsPending) return;
        int reset = course.ResetSequence;
        scheduler.Queue(Capture, () => isActiveAndEnabled && course.ResetSequence == reset, Fail);
    }

    void Capture()
    {
        if (course.drone.HasPackage || course.CollisionObserved || !GetComponent<Rigidbody>().isKinematic)
            throw new InvalidOperationException("Invalid stationary surround state.");
        if (assembly == null || assembly.reset_sequence != course.ResetSequence)
        {
            assembly = StudyGeometryAudit.Capture(course.drone, true);
            stoppedAt = double.PositiveInfinity;
            Physics.SyncTransforms();
            foreach (var part in assembly.components)
                if (!ClearBox(transform, part, Vector3.zero))
                    throw new InvalidOperationException("Initial surround assembly overlaps an obstacle.");
            nextSetup = 0;
        }
        if ((!FirstStop && transform.position != assembly.root_unity_world) || transform.rotation != assembly.rotation_unity_world)
            throw new InvalidOperationException("Stationary surround pose changed.");
        if (Time.realtimeSinceStartupAsDouble >= nextSetup)
        {
            publisher.PublishSetup(configuration.id, assembly);
            nextSetup = Time.realtimeSinceStartupAsDouble + 1;
        }
        // Bound synchronous readback per frame so commands can run between camera pairs.
        int budget = FirstStop ? 2 : nextCapture.Length;
        for (int visited = 0; visited < nextCapture.Length && budget > 0; visited++)
        {
            int i = nextSource;
            nextSource = (nextSource + 1) % nextCapture.Length;
            if (Time.realtimeSinceStartupAsDouble < nextCapture[i]) continue;
            var head = configuration.sources[i];
            publisher.Publish(rig.Acquire(i, FirstStop ? "first_stop" : "stationary", head.id == PackageView));
            nextCapture[i] = Time.realtimeSinceStartupAsDouble + head.interval_seconds;
            budget--;
        }
    }

    public void ConfirmStop()
    {
        if (secondStop && assembly != null && assembly.reset_sequence == course.ResetSequence &&
            Mathf.Abs(Vector3.Distance(transform.position, assembly.root_unity_world) - .1f) < .0001f)
            stoppedAt = Time.realtimeSinceStartupAsDouble;
    }

    public bool Allows(Vector3 target, float speed)
    {
        float limit = secondStop && Time.realtimeSinceStartupAsDouble - stoppedAt >= 6 ? .2f : .1f;
        if (observationAccess) limit = 5f;
        return FirstStop && isActiveAndEnabled && assembly != null && assembly.reset_sequence == course.ResetSequence &&
            !course.drone.HasPackage && !course.CollisionObserved && speed <= .1f &&
            transform.rotation == assembly.rotation_unity_world &&
            Vector3.Distance(assembly.root_unity_world, target) <= limit + .00001f;
    }

    // The course's ordinary per-collider checks omit empty corners and ignore the
    // package. Guard the complete unloaded boxes, including sub-millimetre moves.
    public bool Sweep(Vector3 target)
    {
        if (!Allows(target, 0)) return false;
        Physics.SyncTransforms();
        foreach (var part in assembly.components)
            if (!ClearBox(transform, part, target - transform.position)) return false;
        return true;
    }

    public static bool ClearBox(Transform root, StudyGeometryAudit.Component box, Vector3 travel)
    {
        Vector3 center = root.TransformPoint((box.minimum_unity_body + box.maximum_unity_body) * .5f);
        Vector3 half = (box.maximum_unity_body - box.minimum_unity_body) * .5f;
        // The enclosing prism conservatively includes both endpoints and the full displacement.
        Vector3 local = root.InverseTransformDirection(travel);
        half += new Vector3(Mathf.Abs(local.x), Mathf.Abs(local.y), Mathf.Abs(local.z)) * .5f;
        foreach (var other in Physics.OverlapBox(center + travel * .5f, half, root.rotation,
                     Physics.AllLayers, QueryTriggerInteraction.Ignore))
            if (!other.transform.IsChildOf(root)) return false;
        return true;
    }

    void Fail(Exception error)
    {
        // Startup shader compilation can delay the first Game view. Retry without reusing observations.
        if (error is TimeoutException && assembly == null) return;
        Debug.LogException(error, this);
        enabled = false;
    }

    void OnDisable()
    {
        scheduler.Cancel();
        rig?.Dispose();
        publisher = null;
    }
}
