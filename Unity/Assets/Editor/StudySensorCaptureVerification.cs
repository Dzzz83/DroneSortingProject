using System;
using System.Collections;
using System.IO;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Stationary physical study captures. No direct-motion trial or navigation prior.</summary>
[InitializeOnLoad]
public static class StudySensorCaptureVerification
{
    public enum ResponseDirection { Right, Forward }
    public enum VisibilityPhase { None, PickupApproach, GripperAlignment, LoadedLift, DropSupport, ReleasedWithdrawal }
    public enum VisibilityChallenge { None, LowPost, BodyHeightBar, Overhang, ThinPost }
    const float ResponseTravelLimit = 2f, ResponseAccelerationLimit = 1.5f;
    const string Key = "Drone.StudyCapture";
    static IEnumerator routine;
    static StudySensorRig rig;
    static StudyCapturePublisher publisher;
    static string omittedSource;
    static StreamWriter trace;
    static FlightSettings studyModel;
    static int captures;
    static int lastFrame = -1;
    static int lastPhysicalFrame = -1;
    static WarehouseCourse supervisedCourse;
    static PhysicsFlightController supervisedFlight;
    static double physicalDeadline;
    static bool attachmentOrientationKnown;
    static Quaternion attachmentOrientation;
    static BoxCollider visibilitySupport;
    static BoxCollider visibilityObstacle;
    static string Output => SessionState.GetString(Key + ".Output", "");
    static readonly PhysicsVerificationSession session = new PhysicsVerificationSession(
        Key, Reset, () => Finish(1, "Cancelled before capture completed"));

    [Serializable] sealed class PhysicalSample
    {
        public PhysicsFlightBridge.Sample flight;
        public bool attached, collision;
        public float joint_error_m;
        public float joint_angle_error_degrees;
        public VisibilityTarget[] visibility_targets;
    }

    [Serializable] public sealed class VisibilityTarget
    {
        public string name, kind;
        public Vector3 minimum_ros, maximum_ros;
    }

    [Serializable] sealed class VisibilitySetup
    {
        public int schema_version = 1;
        public string phase;
        public string challenge;
        public float approach_distance_m;
        public float challenge_lateral_offset_m;
        public string scope = "Independent initialized hover; not a performed mission phase or navigation input";
    }

    [Serializable] sealed class ModelAudit
    {
        public float reference_mass_kg, sensor_mass_kg, aircraft_mass_kg, package_mass_kg;
        public Vector3 center_of_mass_unity_local, principal_inertia_kg_m2;
        public Quaternion principal_axes_unity_local;
        public string provenance = "Assumed uniform sensor/housing boxes; not measured hardware";
    }

    [Serializable] sealed class StartupBay
    {
        public int schema_version = 1, reset_sequence;
        public string source = "fixture_collider_survey", session, configuration;
        public bool static_world = true;
        public double acquired_utc_s;
        public Vector3 center_ros;
        public float radius_m;
    }

    [Serializable] sealed class Response
    {
        public string direction;
        public float requested_speed_m_s = .5f, actual_brake_speed_m_s, stop_displacement_m;
        public float corridor_length_m = ResponseTravelLimit;
        public double stop_wall_s, stop_simulation_s;
        public bool loaded;
        public Vector3 brake_start_ros, final_position_ros;
    }

    static StudySensorCaptureVerification()
    {
        EditorApplication.update += Tick;
        EditorApplication.playModeStateChanged += state =>
        {
            // Manual stop destroys Play-owned render targets before EnteredEditMode.
            // Release them while they are still alive; the session reports/restores later.
            if (state == PlayModeStateChange.ExitingPlayMode && SessionState.GetBool(Key, false))
            {
                captureScheduler.Cancel();
                rig?.Dispose();
                rig = null;
            }
        };
    }

    public static void Begin(string configurationPath, string outputPath, bool loaded = false)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode || EditorSceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save scene edits and stop Play first.");
        string originalConfiguration = File.ReadAllText(configurationPath);
        var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(originalConfiguration);
        configuration.Validate();
        if (!Path.IsPathRooted(outputPath) || Directory.Exists(outputPath))
            throw new ArgumentException("Use a fresh absolute output directory.");
        Directory.CreateDirectory(outputPath);
        File.Copy(configurationPath, Path.Combine(outputPath, "configuration.json"));
        session.Begin(true);
        SessionState.SetString(Key + ".Output", outputPath);
        SessionState.SetFloat(Key + ".CaptureSeconds", 5);
        SessionState.SetBool(Key + ".Warehouse", false);
        SessionState.SetBool(Key + ".Loaded", loaded);
        SessionState.SetBool(Key + ".Yaw", false);
        SessionState.SetBool(Key + ".Response", false);
        SessionState.SetBool(Key + ".Live", false);
        SessionState.SetString(Key + ".LossSource", "");
        SessionState.SetInt(Key + ".RgbSourceIndex", -1);
        SessionState.SetInt(Key + ".VisibilityPhase", (int)VisibilityPhase.None);
        SessionState.SetInt(Key + ".VisibilityChallenge", (int)VisibilityChallenge.None);
        SessionState.SetFloat(Key + ".ChallengeOffset", 0);
        SessionState.SetBool(Key + ".Calibration", false);
        SessionState.SetFloat(Key + ".ApproachDistance", 3);
        try
        {
            EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
            EditorApplication.isPlaying = true;
        }
        catch (Exception error) { Finish(1, error.ToString()); throw; }
    }

    // Saved-pose stationary diagnostic only. No fixture geometry or movement approval.
    public static void BeginWarehouse(string configurationPath, string outputPath, bool live = false, bool loaded = false, float captureSeconds = 5)
    {
        if (!float.IsFinite(captureSeconds) || captureSeconds < 5 || captureSeconds > 30)
            throw new ArgumentOutOfRangeException(nameof(captureSeconds), "Use a bounded 5–30 second capture window.");
        var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(configurationPath));
        configuration.Validate();
        int index = Array.FindIndex(configuration.sources, head => head.id == "package-view" && head.kind == "camera");
        if (index < 0) throw new ArgumentException("Warehouse capture requires package-view camera.");
        Begin(configurationPath, outputPath, loaded);
        SessionState.SetFloat(Key + ".CaptureSeconds", captureSeconds);
        SessionState.SetBool(Key + ".Warehouse", true);
        SessionState.SetBool("Drone.PhysicsWarehouse", true);
        SessionState.SetBool(Key + ".Live", live);
        SessionState.SetInt(Key + ".RgbSourceIndex", index);
    }

    public static void BeginYaw(string configurationPath, string outputPath, bool loaded = false)
    {
        Begin(configurationPath, outputPath, loaded);
        SessionState.SetBool(Key + ".Yaw", true);
    }

    public static void BeginLive(string configurationPath, string outputPath, bool loaded = false)
    {
        Begin(configurationPath, outputPath, loaded);
        SessionState.SetBool(Key + ".Live", true);
    }

    public static void BeginLiveLoss(string configurationPath, string outputPath, string source, bool loaded = false)
    {
        var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(configurationPath));
        configuration.Validate();
        if (!Array.Exists(configuration.sources, head => head.id == source))
            throw new ArgumentException("Loss probe needs a declared source.");
        BeginLive(configurationPath, outputPath, loaded);
        SessionState.SetString(Key + ".LossSource", source);
    }

    public static void BeginLiveRgb(string configurationPath, string outputPath, string source, bool loaded = false)
    {
        var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(configurationPath));
        configuration.Validate();
        int index = Array.FindIndex(configuration.sources, head => head.id == source && head.kind == "camera");
        if (index < 0) throw new ArgumentException("Declare one configured camera for study RGB.");
        BeginLive(configurationPath, outputPath, loaded);
        SessionState.SetInt(Key + ".RgbSourceIndex", index);
    }

    public static void BeginVisibility(string configurationPath, string outputPath, VisibilityPhase phase,
        float approachDistance = 3)
    {
        if (!Enum.IsDefined(typeof(VisibilityPhase), phase) || phase == VisibilityPhase.None)
            throw new ArgumentException("Declare a visibility phase.");
        if (!float.IsFinite(approachDistance) || approachDistance < 2 || approachDistance > 6)
            throw new ArgumentException("Approach distance must be 2–6 metres.");
        bool loaded = phase == VisibilityPhase.LoadedLift || phase == VisibilityPhase.DropSupport;
        Begin(configurationPath, outputPath, loaded);
        SessionState.SetInt(Key + ".VisibilityPhase", (int)phase);
        SessionState.SetFloat(Key + ".ApproachDistance", approachDistance);
    }

    public static void BeginCalibration(string configurationPath, string outputPath)
    {
        Begin(configurationPath, outputPath);
        SessionState.SetBool(Key + ".Calibration", true);
    }

    public static void BeginVisibilityChallenge(string configurationPath, string outputPath, VisibilityChallenge challenge,
        float lateralOffset = 0)
    {
        if (!Enum.IsDefined(typeof(VisibilityChallenge), challenge) || challenge == VisibilityChallenge.None)
            throw new ArgumentException("Declare a visibility challenge.");
        if (!float.IsFinite(lateralOffset) || Mathf.Abs(lateralOffset) > .2f)
            throw new ArgumentException("Challenge lateral offset must be within +/-0.2 m.");
        BeginVisibility(configurationPath, outputPath, VisibilityPhase.LoadedLift);
        SessionState.SetInt(Key + ".VisibilityChallenge", (int)challenge);
        SessionState.SetFloat(Key + ".ChallengeOffset", lateralOffset);
    }

    public static void BeginResponse(string configurationPath, string outputPath, bool loaded = false,
        ResponseDirection direction = ResponseDirection.Right)
    {
        if (!Enum.IsDefined(typeof(ResponseDirection), direction)) throw new ArgumentException("Invalid response direction.");
        Begin(configurationPath, outputPath, loaded);
        SessionState.SetBool(Key + ".Response", true);
        SessionState.SetInt(Key + ".ResponseDirection", (int)direction);
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void DisableNetwork()
    {
        if (SessionState.GetBool(Key, false))
            ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }

    static void Reset()
    {
        captureScheduler.Cancel();
        try { (routine as IDisposable)?.Dispose(); }
        finally
        {
            routine = null;
            try { rig?.Dispose(); }
            finally
            {
                rig = null; publisher = null; omittedSource = null;
                visibilitySupport = null;
                visibilityObstacle = null;
                trace?.Dispose(); trace = null; captures = 0; lastFrame = -1;
                lastPhysicalFrame = -1; supervisedCourse = null; supervisedFlight = null; physicalDeadline = 0;
                if (studyModel != null) UnityEngine.Object.DestroyImmediate(studyModel);
                studyModel = null;
                attachmentOrientationKnown = false;
            }
        }
    }

    static readonly RenderedCaptureScheduler captureScheduler = new RenderedCaptureScheduler();

    static void Tick()
    {
        if (!EditorApplication.isPlaying || !(SessionState.GetBool(Key, false)))
        {
            captureScheduler.Cancel();
            return;
        }
        try
        {
            // Set the Play override here; changing it in Edit Mode changes the project preference.
            Application.runInBackground = true;
            // Physical faults/deadlines remain supervised even if rendering is unavailable.
            if (supervisedCourse != null && supervisedFlight != null)
                CheckPhysical(supervisedCourse, supervisedFlight, physicalDeadline);
            var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            int reset = course == null ? -1 : course.ResetSequence;
            captureScheduler.Queue(Advance,
                () => EditorApplication.isPlaying && SessionState.GetBool(Key, false) &&
                    (course == null || course.ResetSequence == reset),
                error => { Debug.LogException(error); Finish(1, error.ToString()); });
        }
        catch (Exception error) { Debug.LogException(error); Finish(1,error.ToString()); }
    }

    static void Advance()
    {
        if (!SessionState.GetBool(Key, false) || !EditorApplication.isPlaying) return;
        if (Time.frameCount < 3 || lastFrame == Time.frameCount) return;
        lastFrame = Time.frameCount;
        try
        {
            if (routine == null) routine = Capture();
            if (routine.MoveNext()) return;
            Finish(0, "Stationary capture completed; movement readiness unverified");
        }
        catch (Exception error) { Debug.LogException(error); Finish(1, error.ToString()); }
    }

    static void Finish(int code, string message)
    {
        int count = captures;
        session.Complete(code, result => File.WriteAllText(Path.Combine(Output, "capture-result.txt"),
            "exit=" + result + " captures=" + count + "\n" + message));
    }

    static IEnumerator Capture()
    {
        yield return null; // Course Start composes the normal physics controller first.
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var handling = course.drone;
        var flight = handling.GetComponent<PhysicsFlightController>();
        if (flight == null || !flight.Initialized) throw new InvalidOperationException("Physics profile not initialized.");
        handling.GetComponent<DroneCameraPublisher>().enabled = false;
        handling.GetComponent<ForwardObstacleCamera>().enabled = false;
        handling.GetComponent<FixedLidar>().enabled = false;
        handling.GetComponent<DroneObstacleSensorPublisher>().enabled = false;
        var origin = new Vector3(-200, 3, -200);
        var packagePosition = new Vector3(-200, .5f, -196);
        var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(Path.Combine(Output, "configuration.json")));
        var visibilityPhase = (VisibilityPhase)SessionState.GetInt(Key + ".VisibilityPhase", 0);
        var visibilityChallenge = (VisibilityChallenge)SessionState.GetInt(Key + ".VisibilityChallenge", 0);
        float approachDistance = SessionState.GetFloat(Key + ".ApproachDistance", 3);
        // Keep metadata I/O inside Tick's protected coroutine so failure also
        // retires the session and restores Play/profile/frame settings.
        if (visibilityPhase != VisibilityPhase.None)
            File.WriteAllText(Path.Combine(Output, "visibility-fixture.json"),
                JsonUtility.ToJson(new VisibilitySetup { phase = visibilityPhase.ToString(),
                    challenge = visibilityChallenge.ToString(),
                    challenge_lateral_offset_m = SessionState.GetFloat(Key + ".ChallengeOffset", 0),
                    approach_distance_m = visibilityPhase == VisibilityPhase.PickupApproach ? approachDistance : 0 }, true));
        if (visibilityPhase == VisibilityPhase.PickupApproach)
            packagePosition = new Vector3(origin.x, .3f, origin.z - approachDistance);
        if (visibilityPhase == VisibilityPhase.GripperAlignment)
        {
            // A separate initialization above the resting package, not a descent.
            float mountOffset = handling.packageMount.position.y - handling.transform.position.y;
            origin.y = .3f + .15f - mountOffset;
            packagePosition = new Vector3(-200, .3f, -200);
        }
        if (visibilityPhase == VisibilityPhase.DropSupport) origin.y = 2.2f;
        if (visibilityPhase == VisibilityPhase.ReleasedWithdrawal)
        {
            origin = new Vector3(-200, 2.2f, -198.5f);
            packagePosition = new Vector3(-200, .8f, -200);
        }
        if (SessionState.GetBool(Key + ".Calibration", false))
        {
            // Camera range is optical Z: its far corners extend beyond that
            // Euclidean distance. Park beyond every head's full sensing sphere,
            // including its mount offset and clearance for the package's extent.
            float reach = 5;
            foreach (var head in configuration.sources)
            {
                float radius = head.maximum_range;
                if (head.kind == "camera")
                {
                    float horizontal = Mathf.Tan(head.horizontal_fov_degrees * Mathf.Deg2Rad / 2);
                    float vertical = Mathf.Tan(head.vertical_fov_degrees * Mathf.Deg2Rad / 2);
                    radius *= Mathf.Sqrt(1 + horizontal * horizontal + vertical * vertical);
                }
                reach = Mathf.Max(reach, head.mount_position.magnitude + radius + 5);
            }
            packagePosition = new Vector3(origin.x + reach, .3f, origin.z + reach);
        }
        bool warehouse = SessionState.GetBool(Key + ".Warehouse", false);
        if (!warehouse)
        {
            // Initialization only: no attached assembly or measurement exists yet.
            course.SetBenchStart(origin, packagePosition);
            Physics.SyncTransforms();
            flight.ResetFlight(); // Also establishes the bridge origin after fixture placement.
            // The original bench floor is collision-only. Add a coincident rendered
            // surface so the depth camera can actually observe it, without a second collider.
            var floor = GameObject.CreatePrimitive(PrimitiveType.Cube);
            floor.name = "Study rendered floor";
            floor.transform.position = new Vector3(-200, -.1f, -200);
            floor.transform.localScale = new Vector3(80, .2f, 80);
            floor.GetComponent<Collider>().enabled = false;
            float wallDistance = visibilityPhase == VisibilityPhase.PickupApproach ? approachDistance + 2 : 5;
            AddBox("Study calibration wall", origin + new Vector3(0, 0, -wallDistance), new Vector3(12, 6, .2f));
            AddBox("Study placement support", new Vector3(-194, .25f, -200), new Vector3(2, .5f, 2));
            if (visibilityPhase == VisibilityPhase.DropSupport || visibilityPhase == VisibilityPhase.ReleasedWithdrawal)
                visibilitySupport = AddBox("Study visibility support", new Vector3(-200, .25f, -200),
                    new Vector3(2, .5f, 2)).GetComponent<BoxCollider>();
            // Independent stationary geometric challenges, two metres ahead. Their
            // collider bounds are evaluator targets, never a navigation/map prior.
            if (visibilityChallenge == VisibilityChallenge.LowPost)
                visibilityObstacle = AddBox("Study low post", origin + new Vector3(0, -2, -2),
                    new Vector3(.15f, 2, .15f)).GetComponent<BoxCollider>();
            if (visibilityChallenge == VisibilityChallenge.ThinPost)
                visibilityObstacle = AddBox("Study thin post", origin + new Vector3(0, -2, -2),
                    new Vector3(.02f, 2, .02f)).GetComponent<BoxCollider>();
            if (visibilityChallenge == VisibilityChallenge.BodyHeightBar)
                visibilityObstacle = AddBox("Study body-height bar", origin + new Vector3(0, .1f, -2),
                    new Vector3(3, .15f, .15f)).GetComponent<BoxCollider>();
            if (visibilityChallenge == VisibilityChallenge.Overhang)
                visibilityObstacle = AddBox("Study overhang", origin + new Vector3(0, .65f, -2),
                    new Vector3(3, .2f, 1)).GetComponent<BoxCollider>();
            if (visibilityObstacle != null)
                visibilityObstacle.transform.position += Vector3.right * SessionState.GetFloat(Key + ".ChallengeOffset", 0);
        }
        rig = new StudySensorRig(configuration, handling);
        float referenceMass = flight.Settings.mass;
        studyModel = StudyMassProperties.Compose(flight.Settings, configuration);
        flight.ConfigureStudyModel(studyModel);
        File.WriteAllText(Path.Combine(Output, "model-audit.json"), JsonUtility.ToJson(new ModelAudit {
            reference_mass_kg = referenceMass, sensor_mass_kg = studyModel.mass - referenceMass,
            aircraft_mass_kg = flight.Body.mass, package_mass_kg = course.package.GetComponent<Rigidbody>().mass,
            center_of_mass_unity_local = flight.Body.centerOfMass,
            principal_inertia_kg_m2 = flight.Body.inertiaTensor,
            principal_axes_unity_local = flight.Body.inertiaTensorRotation
        }, true));
        Application.runInBackground = true;
        QualitySettings.vSyncCount = 0;
        Application.targetFrameRate = 60;
        if (SessionState.GetBool(Key + ".Live", false))
        {
            var connection = ROSConnection.GetOrCreateInstance();
            // Register study topics before connecting, and connect before warm-up:
            // otherwise normal telemetry overflows its bounded queues for ten
            // seconds while the transport is deliberately disconnected.
            publisher = new StudyCapturePublisher(connection,
                File.ReadAllBytes(Path.Combine(Output, "configuration.json")), configuration.sources.Length,
                SessionState.GetInt(Key + ".RgbSourceIndex", -1) >= 0
                    ? configuration.sources[SessionState.GetInt(Key + ".RgbSourceIndex", -1)].id : "");
            if (!connection.HasConnectionThread) connection.Connect();
        }
        double deadline = EditorApplication.timeSinceStartup + (SessionState.GetBool(Key + ".Yaw", false) ? 180 : 90);
        supervisedCourse = course; supervisedFlight = flight; physicalDeadline = deadline;
        // Warm HDRP at the actual study pose before collecting accepted observations.
        double warmUntil = EditorApplication.timeSinceStartup + 10;
        while (EditorApplication.timeSinceStartup < warmUntil || !flight.Stopped)
        {
            CheckPhysical(course, flight, deadline);
            yield return null;
        }
        if (SessionState.GetBool(Key + ".Loaded", false))
        {
            handling.gripper.Close();
            while (!handling.gripper.AtTarget) { CheckPhysical(course, flight, deadline); yield return null; }
            // Fixture attachment before measured capture; aircraft is never teleported.
            var body = course.package.GetComponent<Rigidbody>();
            course.package.transform.SetPositionAndRotation(
                handling.packageMount.position + Vector3.down * .15f, handling.packageMount.rotation);
            body.position = course.package.transform.position;
            body.rotation = handling.packageMount.rotation;
            body.linearVelocity = flight.Body.linearVelocity;
            body.angularVelocity = Vector3.zero;
            Physics.SyncTransforms();
            if (!handling.PickUpPackage()) throw new InvalidOperationException("Fixture pickup failed: " + handling.Status);
            while (handling.IsBusy || !flight.Stopped) { CheckPhysical(course, flight, deadline); yield return null; }
            if (!handling.HasPackage || course.package.GetComponent<FixedJoint>() == null || body.isKinematic)
                throw new InvalidOperationException("Load is not a separate jointed body.");
        }
        var next = new double[configuration.sources.Length];
        var counts = new int[next.Length];
        var assembly = StudyGeometryAudit.Capture(handling, warehouseHitboxes: warehouse);
        File.WriteAllText(Path.Combine(Output, "assembly-geometry.json"), JsonUtility.ToJson(assembly, true));
        publisher?.PublishSetup(configuration.id, assembly);
        trace = new StreamWriter(new FileStream(Path.Combine(Output, "physical.jsonl"), FileMode.CreateNew));
        double captureUntil = EditorApplication.timeSinceStartup + Math.Max(SessionState.GetFloat(Key + ".CaptureSeconds", 5), publisher == null ? 5 : 15);
        double omitAfter = EditorApplication.timeSinceStartup + 5;
        double nextSetup = EditorApplication.timeSinceStartup + 1;
        bool complete = false;
        while (!complete)
        {
            CheckPhysical(course, flight, deadline);
            complete = EditorApplication.timeSinceStartup >= captureUntil;
            foreach (int count in counts) if (count < 5) complete = false;
            if (complete) break;
            if (publisher != null && EditorApplication.timeSinceStartup >= omitAfter)
                omittedSource = SessionState.GetString(Key + ".LossSource", "");
            if (publisher != null && EditorApplication.timeSinceStartup >= nextSetup)
            {
                publisher.PublishSetup(configuration.id, assembly);
                nextSetup = EditorApplication.timeSinceStartup + 1;
            }
            CaptureDue(configuration, next, counts, visibilityPhase == VisibilityPhase.None ? "stationary" : visibilityPhase.ToString());
            yield return null;
        }
        if (SessionState.GetBool(Key + ".Response", false))
        {
            Vector3 originPosition = flight.Body.position;
            var responseDirection = (ResponseDirection)SessionState.GetInt(Key + ".ResponseDirection", 0);
            Vector3 direction = Vector3.ProjectOnPlane(flight.Body.rotation *
                (responseDirection == ResponseDirection.Right ? Vector3.right : Vector3.back), Vector3.up).normalized;
            Vector3 end = originPosition + direction * ResponseTravelLimit;
            StudyGeometryAudit.SurveyResponseCorridor(handling, assembly, end);
            File.WriteAllText(Path.Combine(Output, "response-survey.txt"),
                "Evaluator-only static capsule survey; no navigation prior.\nroot travel 0.." + ResponseTravelLimit + " m body " + responseDirection +
                "; assembly radius plus 0.5 m reserve");
            Vector3 heading = Vector3.ProjectOnPlane(flight.Body.rotation * Vector3.back, Vector3.up).normalized;
            if (!flight.SetIntent("VELOCITY", end, direction * .5f, heading))
                throw new InvalidOperationException("Response velocity intent rejected.");
            double speedSince = -1;
            double speedDeadline = EditorApplication.timeSinceStartup + 15;
            while (true)
            {
                CheckPhysical(course, flight, deadline);
                CaptureDue(configuration, next, counts, "response-velocity");
                float progress = Vector3.Distance(flight.Body.position, originPosition);
                if (progress > ResponseAccelerationLimit || EditorApplication.timeSinceStartup > speedDeadline)
                    throw new InvalidOperationException("Response speed did not settle inside its bounded corridor.");
                bool atSpeed = Mathf.Abs(Vector3.Dot(flight.Body.linearVelocity, direction) - .5f) < .025f &&
                    Vector3.ProjectOnPlane(flight.Body.linearVelocity, direction).magnitude < .05f;
                if (!atSpeed) speedSince = -1;
                else if (speedSince < 0) speedSince = Time.timeAsDouble;
                if (speedSince >= 0 && Time.timeAsDouble - speedSince >= .5) break;
                yield return null;
            }
            Vector3 brakePosition = flight.Body.position;
            double brakeWall = EditorApplication.timeSinceStartup, brakeSimulation = Time.timeAsDouble;
            float brakeSpeed = flight.Body.linearVelocity.magnitude;
            flight.Brake("study_response");
            float maximumDisplacement = 0;
            while (!flight.Stopped)
            {
                CheckPhysical(course, flight, deadline);
                CaptureDue(configuration, next, counts, "response-braking");
                maximumDisplacement = Mathf.Max(maximumDisplacement, Vector3.Distance(flight.Body.position, brakePosition));
                if (Vector3.Distance(flight.Body.position, originPosition) > ResponseTravelLimit)
                    throw new InvalidOperationException("Response left its surveyed corridor.");
                yield return null;
            }
            CheckPhysical(course, flight, deadline);
            maximumDisplacement = Mathf.Max(maximumDisplacement, Vector3.Distance(flight.Body.position, brakePosition));
            File.WriteAllText(Path.Combine(Output, "response.json"), JsonUtility.ToJson(new Response {
                direction = responseDirection.ToString(),
                actual_brake_speed_m_s = brakeSpeed, stop_displacement_m = maximumDisplacement,
                stop_wall_s = EditorApplication.timeSinceStartup - brakeWall,
                stop_simulation_s = Time.timeAsDouble - brakeSimulation,
                loaded = handling.HasPackage, brake_start_ros = DroneRosFrames.ToRosWorld(brakePosition),
                final_position_ros = DroneRosFrames.ToRosWorld(flight.Body.position)
            }, true));
        }
        if (SessionState.GetBool(Key + ".Yaw", false))
        {
            float reserve = StudyGeometryAudit.SurveyYawBay(handling, assembly);
            Vector3 anchor = flight.Body.position;
            File.WriteAllText(Path.Combine(Output, "startup-bay.json"), JsonUtility.ToJson(new StartupBay {
                session = course.UnitySessionId, reset_sequence = course.ResetSequence,
                configuration = configuration.id, acquired_utc_s = DroneTelemetryPublisher.UtcSeconds(),
                center_ros = DroneRosFrames.ToRosWorld(anchor), radius_m = assembly.enclosing_radius_m + reserve
            }, true));
            File.WriteAllText(Path.Combine(Output, "yaw-bay.txt"), "Evaluator-only collider survey, no navigation prior.\n" +
                "assembly_radius_m=" + assembly.enclosing_radius_m.ToString("R") + " reserve_m=" + reserve.ToString("R"));
            for (int heading = 0; heading < 8; heading++)
            {
                Vector3 direction = Quaternion.Euler(0, heading * 45, 0) * Vector3.back;
                if (!flight.SetIntent("YAW", anchor, Vector3.zero, direction))
                    throw new InvalidOperationException("Diagnostic yaw intent rejected.");
                double settledSince = -1;
                double turnDeadline = EditorApplication.timeSinceStartup + 15;
                while (true)
                {
                    CheckPhysical(course, flight, deadline);
                    CaptureDue(configuration, next, counts, "yaw-turn-" + heading * 45);
                    if (Vector3.Distance(flight.Body.position, anchor) > reserve / 2)
                        throw new InvalidOperationException("Diagnostic yaw drift consumed reserved margin.");
                    if (EditorApplication.timeSinceStartup > turnDeadline)
                        throw new TimeoutException("Diagnostic yaw failed to settle.");
                    float error = Vector3.Angle(Vector3.ProjectOnPlane(flight.Body.rotation * Vector3.back, Vector3.up), direction);
                    bool settled = error < 2 && flight.Body.angularVelocity.magnitude < 2 * Mathf.Deg2Rad;
                    if (!settled) settledSince = -1;
                    else if (settledSince < 0) settledSince = Time.timeAsDouble;
                    if (settledSince >= 0 && Time.timeAsDouble - settledSince >= .5) break;
                    yield return null;
                }
                flight.Brake("diagnostic_yaw_settled");
                while (!flight.Stopped)
                {
                    CheckPhysical(course, flight, deadline);
                    CaptureDue(configuration, next, counts, "yaw-braking-" + heading * 45);
                    yield return null;
                }
                for (int source = 0; source < next.Length; source++)
                { CaptureOne(source, "yaw-settled-" + heading * 45); captures++; }
                yield return null;
            }
            CheckPhysical(course, flight, deadline);
        }
    }

    static void CaptureDue(StudySensorRig.Configuration configuration, double[] next, int[] counts, string phase)
    {
        for (int i = 0; i < next.Length; i++)
        {
            if (EditorApplication.timeSinceStartup < next[i]) continue;
            var record = CaptureOne(i, phase);
            if (record.loaded != SessionState.GetBool(Key + ".Loaded", false))
                throw new InvalidOperationException("Attachment changed during capture.");
            counts[i]++;
            captures++;
            // Every head continues during turning/braking; never backdate missed captures.
            next[i] = EditorApplication.timeSinceStartup + configuration.sources[i].interval_seconds;
        }
    }

    static StudySensorRig.Record CaptureOne(int index, string phase)
    {
        var acquisition = rig.Acquire(index, phase, index == SessionState.GetInt(Key + ".RgbSourceIndex", -1));
        // A transport-loss probe still acquires/saves the head, so its physical
        // workload and independent trace continue while ROS must age it out.
        if (acquisition.record.source != omittedSource) publisher?.Publish(acquisition);
        StudySensorRig.Save(acquisition, Output);
        return acquisition.record;
    }

    static void CheckPhysical(WarehouseCourse course, PhysicsFlightController flight, double deadline)
    {
        if (EditorApplication.timeSinceStartup > deadline) throw new TimeoutException("Study capture exceeded its wall-time bound.");
        if (flight.State == "FAULT" || course.CollisionObserved)
            throw new InvalidOperationException("Study physical fault/contact: " + flight.Reason + "/" + course.ContactName);
        float error = 0;
        float angleError = 0;
        if (course.drone.HasPackage)
        {
            var body = course.package.GetComponent<Rigidbody>();
            var joint = course.package.GetComponent<FixedJoint>();
            if (joint == null || body.isKinematic || joint.connectedBody != flight.Body)
                throw new InvalidOperationException("Physical attachment lost.");
            error = Vector3.Distance(body.position + body.rotation * Vector3.Scale(joint.anchor, body.transform.lossyScale),
                flight.Body.position + flight.Body.rotation * joint.connectedAnchor);
            if (error > .01f) throw new InvalidOperationException("Load joint error exceeds 0.01 m.");
            Quaternion relative = Quaternion.Inverse(flight.Body.rotation) * body.rotation;
            if (!attachmentOrientationKnown) { attachmentOrientation = relative; attachmentOrientationKnown = true; }
            angleError = Quaternion.Angle(relative, attachmentOrientation);
            if (angleError > .5f) throw new InvalidOperationException("Load joint angle error exceeds 0.5 degrees.");
        }
        if (trace != null && lastPhysicalFrame != Time.frameCount)
        {
            lastPhysicalFrame = Time.frameCount;
            trace.WriteLine(JsonUtility.ToJson(new PhysicalSample {
                flight = flight.GetComponent<PhysicsFlightBridge>().Capture(DroneTelemetryPublisher.UtcSeconds()),
                attached = course.drone.HasPackage, collision = course.CollisionObserved, joint_error_m = error,
                joint_angle_error_degrees = angleError,
                visibility_targets = CaptureVisibilityTargets(course)
            }));
            trace.Flush();
        }
    }

    static VisibilityTarget[] CaptureVisibilityTargets(WarehouseCourse course)
    {
        if (SessionState.GetInt(Key + ".VisibilityPhase", 0) == 0) return null;
        var targets = new System.Collections.Generic.List<VisibilityTarget>();
        Bounds package = course.package.GetComponent<BoxCollider>().bounds;
        targets.Add(VisibilityBox("package", course.drone.HasPackage ? "self_surface" : "external_surface", package));
        targets.Add(VisibilityBox("gripper_alignment", "volume", new Bounds(course.drone.packageMount.position,
            Vector3.one * (2 * course.drone.pickupRadius))));
        if (visibilityObstacle != null)
        {
            Bounds obstacle = visibilityObstacle.bounds;
            // A thin-post hit count must not include the adjacent floor at its
            // base. Use the interior vertical slab for this aliasing diagnostic.
            if ((VisibilityChallenge)SessionState.GetInt(Key + ".VisibilityChallenge", 0) == VisibilityChallenge.ThinPost)
                obstacle.Expand(new Vector3(0, -.2f, 0));
            targets.Add(VisibilityBox("challenge_obstacle", "external_surface", obstacle));
        }
        if (visibilitySupport != null)
        {
            Bounds support = visibilitySupport.bounds;
            targets.Add(VisibilityBox("support_top", "external_surface", new Bounds(
                new Vector3(support.center.x, support.max.y, support.center.z),
                new Vector3(support.size.x, .02f, support.size.z))));
        }
        // A diagnostic region only: its known bounds never label map cells free.
        Vector3 root = course.drone.transform.position;
        targets.Add(VisibilityBox("local_motion_region", "volume", new Bounds(root + new Vector3(0, -.25f, -.25f),
            new Vector3(3, 3.5f, 3.5f))));
        var phase = (VisibilityPhase)SessionState.GetInt(Key + ".VisibilityPhase", 0);
        if (phase == VisibilityPhase.PickupApproach)
        {
            Vector3 abovePackage = new Vector3(package.center.x, root.y, package.center.z);
            targets.Add(VisibilityBox("approach_corridor", "volume", new Bounds((root + abovePackage) / 2,
                new Vector3(Mathf.Abs(root.x - abovePackage.x) + 3, 2, Mathf.Abs(root.z - abovePackage.z) + 3))));
        }
        if (phase == VisibilityPhase.GripperAlignment)
            targets.Add(VisibilityBox("descent_column", "volume", new Bounds(
                new Vector3(root.x, (root.y + 3) / 2, root.z), new Vector3(3, Mathf.Abs(3 - root.y) + 2, 3))));
        if (phase == VisibilityPhase.ReleasedWithdrawal)
            targets.Add(VisibilityBox("withdrawal_region", "volume", new Bounds(root + Vector3.forward * .25f,
                new Vector3(3, 2.5f, 3.5f))));
        return targets.ToArray();
    }

    static VisibilityTarget VisibilityBox(string name, string kind, Bounds bounds)
        => new VisibilityTarget { name = name, kind = kind,
            minimum_ros = DroneRosFrames.ToRosWorld(bounds.min), maximum_ros = DroneRosFrames.ToRosWorld(bounds.max) };

    static GameObject AddBox(string name, Vector3 position, Vector3 scale)
    {
        var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.name = name;
        box.transform.position = position;
        box.transform.localScale = scale;
        return box;
    }
}
