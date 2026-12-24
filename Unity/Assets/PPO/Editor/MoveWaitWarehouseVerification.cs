using System;
using System.IO;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Physical recorder for scripted ROS Move/Wait; no command publisher.</summary>
[InitializeOnLoad]
public static class MoveWaitWarehouseVerification
{
    const string Pending = "MoveWaitVerification.Pending", Running = "MoveWaitVerification.Running";
    static double quiet, doneSince;
    static string Output => Environment.GetEnvironmentVariable("MOVE_WAIT_OUTPUT");
    static MoveWaitWarehouseVerification()
    {
        EditorApplication.update += Tick;
        if (SessionState.GetBool(Pending, false)) Wait();
    }
    public static void Run()
    {
        if (string.IsNullOrEmpty(Output)) throw new InvalidOperationException("MOVE_WAIT_OUTPUT required");
        SessionState.SetBool(Pending, true);
        Wait();
    }
    static void Wait()
    {
        quiet = EditorApplication.timeSinceStartup;
        EditorApplication.update -= Play;
        EditorApplication.update += Play;
    }
    static void Play()
    {
        if (EditorApplication.isCompiling || EditorApplication.isUpdating) quiet = EditorApplication.timeSinceStartup;
        if (EditorApplication.timeSinceStartup - quiet < 10) return;
        EditorApplication.update -= Play;
        SessionState.SetBool(Pending, false);
        WarehouseVerification.ValidateScene();
        Directory.CreateDirectory(Output);
        if (File.Exists(Path.Combine(Output, "physical.jsonl"))) throw new InvalidOperationException("Use a fresh output");
        SessionState.SetBool(Running, true);
        EditorApplication.isPlaying = true;
    }
    [Serializable] class Sample
    {
        public double simulation_time;
        public Vector3 position;
        public bool attached, contact;
        public string trajectory;
    }
    static void Tick()
    {
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying) return;
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        if (!course) return;
        var view = UnityEngine.Object.FindAnyObjectByType<WarehouseCourseViews>();
        if (view) { view.ConfigureRecordingRendering(); view.SelectView(1); view.GetComponent<Camera>().farClipPlane = 25; }
        Application.runInBackground = true;
        QualitySettings.vSyncCount = 0;
        Application.targetFrameRate = 60;
        var commands = course.GetComponent<DroneCommandSubscriber>();
        File.AppendAllText(Path.Combine(Output, "physical.jsonl"), JsonUtility.ToJson(new Sample {
            simulation_time = Time.timeAsDouble, position = DroneRosFrames.ToRosWorld(course.drone.transform.position),
            attached = course.drone.HasPackage, contact = course.CollisionObserved,
            trajectory = commands.TrajectoryStatusJson(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()) }) + "\n");
        if (File.Exists(Path.Combine(Output, "controller.done")) && doneSince == 0) doneSince = EditorApplication.timeSinceStartup;
        if (course.CollisionObserved || (doneSince > 0 && EditorApplication.timeSinceStartup - doneSince > 2) || Time.time > 160)
        {
            SessionState.SetBool(Running, false);
            EditorApplication.isPlaying = false;
            bool passed = !course.CollisionObserved && doneSince > 0;
            EditorApplication.delayCall += () => EditorApplication.Exit(passed ? 0 : 1);
        }
    }
}
