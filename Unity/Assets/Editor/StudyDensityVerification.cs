using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Linq;
using System.Reflection;
using DroneDelivery;
using UnityEditor;
using UnityEngine;

/// <summary>Evaluator-only paired density acquisitions and lightweight passive frame observation.</summary>
[InitializeOnLoad]
public static class StudyDensityVerification
{
    const string Key = "Drone.StudyDensity";
    static StreamWriter frames;
    static int lastRenderedFrame = -1;
    static bool paired;
    static double started;
    static readonly BindingFlags PrivateInstance = BindingFlags.NonPublic | BindingFlags.Instance;

    static StudyDensityVerification()
    {
        EditorApplication.update += Tick;
        AssemblyReloadEvents.beforeAssemblyReload += () => { frames?.Dispose(); frames = null; };
    }

    public static void BeginWarehouse(string configurationPath, string output, bool loaded,
        bool live = false, float captureSeconds = 30, int compareLayers = 0)
    {
        if (live && compareLayers != 0)
            throw new ArgumentException("Keep paired forensic acquisitions outside live performance runs.");
        StudySensorCaptureVerification.BeginWarehouse(configurationPath, output, live, loaded, captureSeconds);
        SessionState.SetString(Key + ".Output", output);
        SessionState.SetInt(Key + ".CompareLayers", compareLayers);
        SessionState.SetBool(Key, true);
        paired = false;
        lastRenderedFrame = -1;
    }

    static void Tick()
    {
        if (!SessionState.GetBool(Key, false)) return;
        string output = SessionState.GetString(Key + ".Output", "");
        if (File.Exists(Path.Combine(output, "capture-result.txt")))
        {
            frames?.Dispose(); frames = null;
            SessionState.SetBool(Key, false);
            return;
        }
        if (!EditorApplication.isPlaying || !File.Exists(Path.Combine(output, "model-audit.json"))) return;
        try
        {
            if (frames == null)
            {
                started = MonotonicSeconds();
                frames = new StreamWriter(new FileStream(Path.Combine(output, "frames.jsonl"), FileMode.CreateNew));
                WriteJson(Path.Combine(output, "performance-environment.json"), new {
                    utc_s = DroneTelemetryPublisher.UtcSeconds(), monotonic_s = started,
                    unity = Application.unityVersion, frame_cap = Application.targetFrameRate,
                    vsync = QualitySettings.vSyncCount, fixed_step_s = Time.fixedDeltaTime,
                    time_scale = Time.timeScale, background = Application.runInBackground,
                    gpu_backend = SystemInfo.graphicsDeviceType.ToString(), gpu = SystemInfo.graphicsDeviceName,
                    cpu = SystemInfo.processorType, cpu_threads = SystemInfo.processorCount,
                    memory_mb = SystemInfo.systemMemorySize,
                    scope = "Distinct rendered frame observations, no ray/mesh forensic work in performance mode."
                });
            }
            int rendered = Time.renderedFrameCount;
            if (rendered != lastRenderedFrame)
            {
                frames.WriteLine(Newtonsoft.Json.JsonConvert.SerializeObject(new {
                    monotonic_s = MonotonicSeconds(), utc_s = DroneTelemetryPublisher.UtcSeconds(),
                    rendered_frame = rendered, frame = Time.frameCount,
                    simulation_s = Time.timeAsDouble, fixed_s = Time.fixedTimeAsDouble
                }));
                lastRenderedFrame = rendered;
            }
            int comparison = SessionState.GetInt(Key + ".CompareLayers", 0);
            if (comparison == 0 || paired) return;
            if (!File.Exists(Path.Combine(output, "assembly-geometry.json"))) return;
            var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(Path.Combine(output, "configuration.json")));
            var cameraPaths = configuration.sources.Where(h => h.kind == "camera")
                .Select(h => Directory.GetFiles(output, h.id + "-*.json").OrderBy(p => p).LastOrDefault()).ToArray();
            if (cameraPaths.Any(p => p == null)) return;
            var field = typeof(StudySensorCaptureVerification).GetField("rig", BindingFlags.NonPublic | BindingFlags.Static);
            var rig = (StudySensorRig)field.GetValue(null);
            var actual = (StudySensorRig.Configuration)typeof(StudySensorRig).GetField("configuration", PrivateInstance).GetValue(rig);
            var handling = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>().drone;
            string destination = Path.Combine(output, "paired");
            CapturePair(rig, actual, handling, destination, comparison);
            // Reuse exactly the same normally rendered camera evidence in both evaluator maps.
            string cameras = Path.Combine(destination, "cameras"); Directory.CreateDirectory(cameras);
            File.Copy(Path.Combine(output, "configuration.json"), Path.Combine(cameras, "configuration.json"));
            foreach (string path in cameraPaths)
                foreach (string extension in new[] { ".json", ".f32" })
                    File.Copy(Path.ChangeExtension(path, extension), Path.Combine(cameras, Path.GetFileName(Path.ChangeExtension(path, extension))));
            paired = true;
        }
        catch (Exception error)
        {
            frames?.Dispose(); frames = null;
            File.WriteAllText(Path.Combine(output, "density-failure.txt"), error.ToString());
            SessionState.SetBool(Key, false);
            EditorApplication.isPlaying = false;
        }
    }

    public static void CapturePair(StudySensorRig rig, StudySensorRig.Configuration configuration,
        PackageHandling handling, string output, int candidateLayers)
    {
        if (Directory.Exists(output)) throw new ArgumentException("Use a fresh pair folder.");
        Directory.CreateDirectory(output);
        int index = Array.FindIndex(configuration.sources, h => h.kind == "lidar");
        if (index < 0) throw new ArgumentException("Pair requires a LiDAR source.");
        var head = configuration.sources[index];
        int originalLayers = head.height;
        string originalId = configuration.id;
        var body = handling.GetComponent<Rigidbody>();
        Vector3 position = body.position; Quaternion rotation = body.rotation;
        var payload = handling.HasPackage ? handling.HeldPackage.GetComponent<Rigidbody>() : null;
        Vector3 payloadPosition = payload == null ? Vector3.zero : payload.position;
        Quaternion payloadRotation = payload == null ? Quaternion.identity : payload.rotation;
        var reports = new List<object>();
        var assembly = StudyGeometryAudit.Capture(handling);
        File.WriteAllText(Path.Combine(output, "assembly-geometry.json"), JsonUtility.ToJson(assembly, true));
        try
        {
            foreach (int layers in new[] { originalLayers, candidateLayers })
            {
                head.height = layers;
                configuration.id = layers == originalLayers ? originalId : "density-pair-" + layers;
                string folder = Path.Combine(output, "layers-" + layers); Directory.CreateDirectory(folder);
                File.WriteAllText(Path.Combine(folder, "configuration.json"), JsonUtility.ToJson(configuration, true));
                var acquisition = rig.Acquire(index, "controlled-density-pair");
                StudySensorRig.Save(acquisition, folder);
                // Heavy independent controls are exclusive to the diagnostic mode.
                var firstHits = new List<object>();
                PhysicsRangeCaptureVerification.Check(acquisition, head, body, handling, reports, firstHits);
                WriteJson(Path.Combine(folder, "first-hits.json"), firstHits);
                PhysicsRangeCaptureVerification.CheckSelfBounds(acquisition.record, handling);
                if (body.position != position || body.rotation != rotation ||
                    payload != null && (payload.position != payloadPosition || payload.rotation != payloadRotation))
                    throw new InvalidOperationException("Physics advanced during density pair.");
            }
            WriteJson(Path.Combine(output, "pair.json"), new {
                passed = true, original_layers = originalLayers, candidate_layers = candidateLayers,
                physics_step_between_variants = false, simulation_s = Time.timeAsDouble,
                aircraft_position_unity = new[] { position.x, position.y, position.z },
                aircraft_rotation_unity = new[] { rotation.x, rotation.y, rotation.z, rotation.w },
                loaded = handling.HasPackage, reports,
                scope = "Controlled evaluator composite; not a normal multi-source acquisition or timing run."
            });
        }
        finally { head.height = originalLayers; configuration.id = originalId; }
    }

    static double MonotonicSeconds() => (double)Stopwatch.GetTimestamp() / Stopwatch.Frequency;
    static void WriteJson(string path, object value) => File.WriteAllText(path,
        Newtonsoft.Json.JsonConvert.SerializeObject(value, Newtonsoft.Json.Formatting.Indented) + "\n");
}
