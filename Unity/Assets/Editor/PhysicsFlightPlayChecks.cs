using System;
using System.Collections;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using DroneDelivery;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Real PlayerLoop/profile/package checks. Direct fixture packets are not a ROS integration run.</summary>
[InitializeOnLoad]
public static class PhysicsFlightPlayChecks
{
    const string Running = "Drone.PhysicsPlayChecks";
    static IEnumerator routine;
    static readonly List<string> checks = new List<string>();
    static readonly List<FrameMeasurement> measurements = new List<FrameMeasurement>();
    static int lastFrame;
    static int lastRenderedFrame = -1, renderedFrames;
    static readonly PhysicsVerificationSession session = new PhysicsVerificationSession(
        Running, ResetState, () => Finish(1, "CANCELLED Play stopped before verification completed"));

    static void ResetState()
    {
        (routine as IDisposable)?.Dispose();
        routine = null;
        lastFrame = lastRenderedFrame = -1;
        renderedFrames = 0;
    }

    [Serializable] sealed class FrameMeasurement
    {
        public int target_fps, repeat, rendered_frames;
        public bool loaded;
        public float commanded_speed_m_s, actual_speed_m_s, stop_distance_m, settled_error_m;
        public double stop_wall_s, simulation_s, wall_s, observed_update_fps, observed_render_fps, maximum_command_gap_s;
    }
    [Serializable] sealed class FrameReport
    {
        public bool graphics_enabled, rendered_check;
        public List<FrameMeasurement> measurements;
    }
    static PhysicsFlightPlayChecks()
    {
        EditorApplication.update += Tick;
        UnityEngine.Rendering.RenderPipelineManager.endCameraRendering += (_, __) => {
            if (Time.frameCount == lastRenderedFrame) return;
            lastRenderedFrame = Time.frameCount;
            renderedFrames++;
        };
    }

    public static void Begin() => BeginChecks(false);
    public static void BeginRendered() => BeginChecks(true);

    static void BeginChecks(bool requireRenderedFrames)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play first.");
        if (requireRenderedFrames && Application.isBatchMode)
            throw new InvalidOperationException("Use the normal Editor with a visible Game view for rendered checks.");
        if (EditorSceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save scene edits before verification.");
        if (requireRenderedFrames)
            EditorApplication.ExecuteMenuItem("Window/General/Game");
        checks.Clear();
        measurements.Clear();
        session.Begin(true);
        SessionState.SetBool(Running + ".RequireRenderedFrames", requireRenderedFrames);
        try
        {
            EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
            PhysicsFlightVerification.LoadSettings();
            EditorApplication.isPlaying = true;
        }
        catch (Exception error)
        {
            Debug.LogException(error);
            Finish(1, "FAILED " + error);
        }
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void Prepare()
    {
        if (SessionState.GetBool(Running, false)) ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }

    static void Require(bool value, string message)
    {
        if (!value) throw new InvalidOperationException(message);
        checks.Add("PASS " + message);
    }

    static void Tick()
    {
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying || Time.frameCount == lastFrame) return;
        lastFrame = Time.frameCount;
        int exit = 0;
        try
        {
            if (routine == null) routine = Run();
            if (routine.MoveNext()) return;
        }
        catch (Exception error) { exit = 1; checks.Add("FAILED " + error); Debug.LogException(error); }
        Finish(exit);
    }

    static void Finish(int exit, string failure = null)
    {
        if (failure != null) checks.Add(failure);
        session.Complete(exit, finalExit => {
            if (finalExit != exit) checks.Add("FAILED session cleanup; see Editor log");
            string output = Environment.GetEnvironmentVariable("PHYSICS_OUTPUT") ?? "../ROS1/build/physics-verification/implementation";
            Directory.CreateDirectory(output);
            File.WriteAllLines(Path.Combine(output, "play-checks.txt"), checks);
            File.WriteAllText(Path.Combine(output, "frame-measurements.json"), JsonUtility.ToJson(new FrameReport {
                graphics_enabled = SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null,
                rendered_check = SessionState.GetBool(Running + ".RequireRenderedFrames", false),
                measurements = measurements
            }, true));
            Debug.Log(finalExit == 0 ? "PHYSICS_PLAY_CHECKS_PASS" : "PHYSICS_PLAY_CHECKS_FAILED");
        });
    }

    static IEnumerator Run()
    {
        yield return null;
        Application.runInBackground = true;
        bool requireRenderedFrames = SessionState.GetBool(Running + ".RequireRenderedFrames", false);
        if (requireRenderedFrames)
            Require(SystemInfo.graphicsDeviceType != UnityEngine.Rendering.GraphicsDeviceType.Null,
                "Rendered check requires an active graphics device");
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var handling = course.drone;
        var flight = handling.GetComponent<PhysicsFlightController>();
        Require(flight != null && !flight.Body.isKinematic && flight.Body.useGravity, "Explicit profile configures a dynamic aircraft");
        Require(!handling.GetComponent<DroneCommandSubscriber>().enabled && !handling.GetComponent<HardcodedWarehouseFlight>().enabled,
            "Competing transform writers disabled");
        Require(Vector3.Distance(flight.Body.position, new Vector3(-200, 10, -200)) < .1f, "Bench initializes outside the warehouse");
        // This checks physics timing, not rendered/perception throughput.
        foreach (var publisher in handling.GetComponents<DroneCameraPublisher>()) publisher.enabled = false;
        foreach (var lidar in handling.GetComponents<FixedLidar>()) lidar.enabled = false;
        var bridge = handling.GetComponent<PhysicsFlightBridge>();
        foreach (int fps in new[] { 30, 60 })
        foreach (bool loaded in new[] { false, true })
        foreach (float speed in new[] { .5f, 1f, 2f })
        for (int repeat = 0; repeat < 3; repeat++)
        {
            QualitySettings.vSyncCount = 0;
            Application.targetFrameRate = fps;
            course.ResetTrial();
            double deadline = DroneTelemetryPublisher.UtcSeconds() + 5;
            while (!flight.Stopped && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
            Require(flight.Stopped, "Runtime hover ready after reset");
            if (loaded)
            {
                handling.gripper.Close();
                deadline = DroneTelemetryPublisher.UtcSeconds() + 3;
                while (!handling.gripper.AtTarget && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
                PlacePackageForPickup(course);
                deadline = DroneTelemetryPublisher.UtcSeconds() + 2;
                while (handling.IsBusy && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
                Require(handling.HeldPackage == course.package && !course.package.GetComponent<Rigidbody>().isKinematic && course.package.transform.parent != handling.packageMount,
                    "Runtime pickup retains a separate dynamic load without parenting");
            }
            int sequence = 0, stop = 1;
            double previousCommandAt = 0, maximumCommandGap = 0;
            Action<string, Vector3> send = (mode, velocity) => {
                double now = DroneTelemetryPublisher.UtcSeconds();
                if (previousCommandAt > 0) maximumCommandGap = Math.Max(maximumCommandGap, now - previousCommandAt);
                previousCommandAt = now;
                bridge.Receive(JsonUtility.ToJson(new PhysicsFlightBridge.Command {
                    schema_version = 1, unity_session_id = bridge.Session, reset_sequence = bridge.ResetSequence,
                    sequence = ++sequence, stop_sequence = stop, restart_stop_sequence = stop,
                    mode = mode, issued_utc_s = now, expires_utc_s = now + .2,
                    target = new[] { -200f, -200f, 10f }, velocity = new[] { velocity.x, velocity.z, velocity.y },
                    heading = new[] { 0f, -1f, 0f }
                }), now);
            };
            send("HOLD", Vector3.zero);
            deadline = DroneTelemetryPublisher.UtcSeconds() + 5;
            while (!bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).stopped && DroneTelemetryPublisher.UtcSeconds() < deadline)
            { send("HOLD", Vector3.zero); yield return null; }
            Require(bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).stopped, "Runtime HOLD physically settles");
            float simulationStart = Time.time;
            double wallStart = DroneTelemetryPublisher.UtcSeconds();
            int frameStart = Time.frameCount;
            int renderedStart = renderedFrames;
            maximumCommandGap = 0;
            while (Time.time - simulationStart < 5 && DroneTelemetryPublisher.UtcSeconds() - wallStart < 10)
            {
                send("VELOCITY", Vector3.right * speed);
                if (flight.Mode != "VELOCITY" || flight.State != "TRACKING")
                    throw new InvalidOperationException($"Runtime travel lost authorization: mode={flight.Mode} state={flight.State} reason={flight.Reason} maxCommandGap={maximumCommandGap:F6}s loaded={loaded} speed={speed} repeat={repeat} fps={fps}");
                if (flight.State == "FAULT" || course.CollisionObserved)
                    throw new InvalidOperationException("Runtime travel fault/contact: " + flight.Reason + "/" + course.ContactName);
                yield return null;
            }
            Require(Time.time - simulationStart >= 5, "Runtime simulation progresses without extending authorization");
            Require(flight.State != "FAULT" && !course.CollisionObserved, "Runtime travel has no fault/contact");
            float actualSpeed = Vector3.Dot(flight.Body.linearVelocity, Vector3.right);
            Require(Mathf.Abs(actualSpeed - speed) <= speed * .05f,
                $"Runtime reaches requested directional speed before braking: actual={actualSpeed} requested={speed}");
            Vector3 stopStart = flight.Body.position;
            double stopWall = DroneTelemetryPublisher.UtcSeconds();
            stop = sequence + 1;
            send("HOLD", Vector3.zero);
            while (!bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).stopped && DroneTelemetryPublisher.UtcSeconds() - stopWall < 5)
            { send("HOLD", Vector3.zero); yield return null; }
            Require(bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).stopped && flight.State != "FAULT", "Runtime stop acknowledged within five wall seconds");
            double measuredAt = DroneTelemetryPublisher.UtcSeconds();
            var measurement = new FrameMeasurement {
                target_fps = fps, loaded = loaded, repeat = repeat, commanded_speed_m_s = speed, actual_speed_m_s = actualSpeed,
                rendered_frames = renderedFrames - renderedStart,
                observed_update_fps = (Time.frameCount - frameStart) / (measuredAt - wallStart),
                observed_render_fps = (renderedFrames - renderedStart) / (measuredAt - wallStart),
                maximum_command_gap_s = maximumCommandGap,
                stop_distance_m = Vector3.Distance(stopStart, flight.Body.position),
                settled_error_m = Vector3.Distance(flight.Target, flight.Body.position),
                stop_wall_s = measuredAt - stopWall,
                simulation_s = Time.time - simulationStart, wall_s = measuredAt - wallStart
            };
            measurements.Add(measurement);
            if (requireRenderedFrames)
                Require(Math.Abs(measurement.observed_render_fps - fps) <= fps * .1,
                    $"Measured render rate reaches target {fps} FPS within 10% loaded={loaded} repeat={repeat}: {measurement.observed_render_fps:F2}");
            Require(Math.Abs(measurement.observed_update_fps - fps) <= fps * .1,
                $"Measured update rate reaches target {fps} FPS within 10% loaded={loaded} repeat={repeat}: {measurement.observed_update_fps:F2}");
            string recordedMeasurement = "MEASURE " + JsonUtility.ToJson(measurement);
            checks.Add(recordedMeasurement);
            Debug.Log(recordedMeasurement);
            if (loaded)
            {
                send("VELOCITY", Vector3.right * .5f);
                deadline = DroneTelemetryPublisher.UtcSeconds() + 1;
                while (DroneTelemetryPublisher.UtcSeconds() < deadline) { send("VELOCITY", Vector3.right * .5f); yield return null; }
                Vector3 before = course.package.GetComponent<Rigidbody>().linearVelocity;
                Require(before.magnitude > .1f && handling.DropPackage(), "Normal drop releases a moving physical load");
                Require(Vector3.Distance(before, course.package.GetComponent<Rigidbody>().linearVelocity) < .001f, "Normal drop preserves release velocity");
                yield return null;
                course.ResetTrial();
                yield return null;
                Require(!handling.HasPackage && course.package.Owner == null && course.package.GetComponent<FixedJoint>() == null,
                    "Runtime reset clears load/joint and invalidates old commands");
                deadline = DroneTelemetryPublisher.UtcSeconds() + 5;
                while (!flight.Stopped && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
                handling.gripper.Close();
                deadline = DroneTelemetryPublisher.UtcSeconds() + 3;
                while (!handling.gripper.AtTarget && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
                PlacePackageForPickup(course);
                deadline = DroneTelemetryPublisher.UtcSeconds() + 2;
                while (handling.IsBusy && DroneTelemetryPublisher.UtcSeconds() < deadline) yield return null;
                Require(handling.HasPackage, "Reset permits another real pickup");
                stop = sequence + 1;
                send("HOLD", Vector3.zero);
                deadline = DroneTelemetryPublisher.UtcSeconds() + 5;
                while (!bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).stopped && DroneTelemetryPublisher.UtcSeconds() < deadline)
                { send("HOLD", Vector3.zero); yield return null; }
                deadline = DroneTelemetryPublisher.UtcSeconds() + 1;
                while (DroneTelemetryPublisher.UtcSeconds() < deadline) { send("VELOCITY", Vector3.right * .5f); yield return null; }
                stop = sequence + 1;
                send("HOLD", Vector3.zero);
                Require(handling.HasPackage && flight.State == "BRAKING", "Reset scenario is carrying and physically braking");
                int previousReset = course.ResetSequence;
                course.ResetTrial();
                yield return null;
                Require(course.ResetSequence == previousReset + 1 && !handling.HasPackage && course.package.Owner == null &&
                    course.package.GetComponent<FixedJoint>() == null && bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).accepted_sequence == 0 &&
                    flight.Body.linearVelocity.magnitude < .05f,
                    $"Carrying/braking reset clears joint, motion history and command identity: reset={course.ResetSequence}/{previousReset + 1} " +
                    $"held={handling.HasPackage} owner={course.package.Owner} joint={course.package.GetComponent<FixedJoint>()} " +
                    $"sequence={bridge.Capture(DroneTelemetryPublisher.UtcSeconds()).accepted_sequence} velocity={flight.Body.linearVelocity}");
            }
        }
        foreach (bool loaded in new[] { false, true })
        foreach (float speed in new[] { .5f, 1f, 2f })
        {
            var lowRate = measurements.Where(m => m.loaded == loaded && m.commanded_speed_m_s == speed && m.target_fps == 30).ToArray();
            var highRate = measurements.Where(m => m.loaded == loaded && m.commanded_speed_m_s == speed && m.target_fps == 60).ToArray();
            Require(lowRate.Length == 3 && highRate.Length == 3, "Three fresh trials at each frame rate");
            for (int repeat = 0; repeat < 3; repeat++)
            {
                Require(Mathf.Abs(lowRate[repeat].stop_distance_m - highRate[repeat].stop_distance_m) <=
                    Mathf.Max(.01f, highRate[repeat].stop_distance_m * .05f),
                    $"Frame-rate stopping convergence loaded={loaded} speed={speed} repeat={repeat}");
                Require(Mathf.Abs(lowRate[repeat].settled_error_m - highRate[repeat].settled_error_m) <=
                    Mathf.Max(.01f, highRate[repeat].settled_error_m * .05f),
                    $"Frame-rate settled-error convergence loaded={loaded} speed={speed} repeat={repeat}");
            }
        }
    }

    static void PlacePackageForPickup(WarehouseCourse course)
    {
        var handling = course.drone;
        var body = course.package.GetComponent<Rigidbody>();
        course.package.transform.SetPositionAndRotation(handling.packageMount.position - Vector3.up * .15f, handling.packageMount.rotation);
        body.position = course.package.transform.position;
        body.rotation = handling.packageMount.rotation;
        body.linearVelocity = body.angularVelocity = Vector3.zero;
        Physics.SyncTransforms();
        Require(handling.PickUpPackage(), "Normal gripper workflow starts in physics mode");
    }
}
