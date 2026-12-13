using System;
using System.IO;
using System.Linq;
using System.Collections.Generic;
using System.Threading.Tasks;
using UnityEditor;
using UnityEngine;
using UnityEngine.Rendering;

/// <summary>Independent mesh/depth and acquisition lifecycle checks; no geometry enters ROS.</summary>
public static class CaptureSynchronizationVerification
{
    const float StaticToleranceMetres = .0001f;
    static readonly List<double> queueDelays = new List<double>();
    // Row/column directions from the historical, separately identified 35-cell probe.
    static readonly int[,] HistoricalPixels = {
        {228,0},{228,4},{256,0},{260,0},{264,0},{264,12},{312,20},{316,24},
        {316,28},{324,8},{328,72},{420,0},{504,0},{504,4},{504,76},{504,88},
        {504,92},{504,116},{504,156},{504,168},{516,156},{516,164},{548,144},{576,140},{588,128}
    };

    static async Task Until(Func<bool> predicate, double seconds = 60)
    {
        double deadline = EditorApplication.timeSinceStartup + seconds;
        while (!predicate())
        {
            if (EditorApplication.timeSinceStartup > deadline) throw new TimeoutException("Verification wait expired.");
            await Task.Delay(10);
        }
    }

    static async Task Acquire(Action acquisition)
    {
        var scheduler = new RenderedCaptureScheduler();
        bool done = false;
        Exception failure = null;
        double queuedAt = Time.realtimeSinceStartupAsDouble;
        scheduler.Queue(() => { queueDelays.Add(Time.realtimeSinceStartupAsDouble-queuedAt); acquisition(); done = true; },
            () => EditorApplication.isPlaying,
            error => { failure = error; done = true; });
        try { await Until(() => done || !EditorApplication.isPlaying, 10); }
        finally { scheduler.Cancel(); }
        if (failure != null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
        if (!done) throw new InvalidOperationException("Play Mode ended before acquisition.");
    }

    public static async Task<string> RunWarehouse(string configuration, string output)
    {
        bool enteredEditMode = false;
        Action<PlayModeStateChange> modeChanged = state => {
            if (state == PlayModeStateChange.EnteredEditMode) enteredEditMode = true;
        };
        EditorApplication.playModeStateChanged += modeChanged;
        try
        {

            queueDelays.Clear();
            StudySensorCaptureVerification.BeginWarehouse(configuration, output, loaded: true, captureSeconds: 20);
            var reports = new List<object>();
            Exception failure = null;
            try
            {
                await Until(() => File.Exists(Path.Combine(output, "assembly-geometry.json")));
                var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
                if (!course.drone.HasPackage) throw new InvalidOperationException("No attached package.");
                bool geometryPassed = true;
                foreach (string source in new[] { "front", "package-view" })
                {
                    var sensor = GameObject.Find("Study_" + source).GetComponent<DroneRgbCamera>();
                    using (var capture = new RgbDepthCapture(sensor, .000001f, 10000))
                    {
                        // Unsafe direct entry is rejected before any GPU request.
                        bool rejected = false;
                        try { capture.Capture(false); }
                        catch (InvalidOperationException) { rejected = true; }
                        if (!rejected) throw new Exception("Unsafe immediate entry was accepted.");
                        for (int repeat = 0; repeat < 2; repeat++)
                        {
                            await Acquire(() => geometryPassed &= CheckWarehouse(sensor, capture, source, repeat, reports));
                        }
                    }
                }
                await CheckControls(reports);
                await CheckForward(course, reports);
                await CheckCancellation(reports);
                if (!geometryPassed) throw new Exception("Warehouse geometry/depth mismatches; inspect every retained sample.");
            }
            catch (Exception error) { failure = error; }
            // The containing fixture owns Play/profile cleanup and independent physical acceptance.
            await Until(() => File.Exists(Path.Combine(output, "capture-result.txt")), 90);
            await Until(() => enteredEditMode, 15);
            string physical = File.ReadAllText(Path.Combine(output, "capture-result.txt"));
            File.WriteAllText(Path.Combine(output, "synchronization.json"),
                Newtonsoft.Json.JsonConvert.SerializeObject(new {
                    passed = failure == null && physical.StartsWith("exit=0 "),
                    tolerance_m = StaticToleranceMetres, physical, failure = failure?.ToString(), reports,
                    queue_delays_s = queueDelays.ToArray(), unity_version = Application.unityVersion,
                    source_hashes = SourceHashes()
                }, Newtonsoft.Json.Formatting.Indented));
            if (failure != null) System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(failure).Throw();
            if (!physical.StartsWith("exit=0 ")) throw new Exception(physical);
            return "Geometry, depth semantics and lifecycle checks passed: " + output;
        }
        finally { EditorApplication.playModeStateChanged -= modeChanged; }
    }

    static bool CheckWarehouse(DroneRgbCamera sensor, RgbDepthCapture capture,
        string source, int repeat, List<object> reports)
    {
        var camera = sensor.SensorCamera;
        var frame = capture.Capture(true);
        var pixels = source == "package-view"
            ? Enumerable.Range(0, HistoricalPixels.GetLength(0)).Select(i =>
                new Vector2Int(HistoricalPixels[i,1], HistoricalPixels[i,0])).ToArray()
            : new[] { new Vector2Int(frame.Width/5,frame.Height/4),
                new Vector2Int(frame.Width/2,frame.Height/2),
                new Vector2Int(frame.Width*4/5,frame.Height*3/4) };
        float fy = frame.Height / (2 * Mathf.Tan(camera.fieldOfView * Mathf.Deg2Rad / 2));
        var samples = new List<object>();
        int mismatches = 0;
        foreach (var pixel in pixels)
        {
            var direction = frame.CameraRotation * new Vector3(
                (pixel.x - (frame.Width-1)*.5f)/fy,
                -(pixel.y - (frame.Height-1)*.5f)/fy, 1).normalized;
            object nearest = Nearest(camera, direction);
            var hit = nearest == null ? null : Newtonsoft.Json.Linq.JObject.FromObject(nearest);
            float actual = frame.DepthMetres[pixel.y*frame.Width+pixel.x];
            float expected = hit == null ? float.NaN : (float)hit["optical_z_m"];
            double projectionBias = hit == null ? 0 : PredictMetricDepth(expected,camera)-expected;
            double bound = StaticToleranceMetres + (source == "front" ? Math.Abs(projectionBias) : 0);
            bool matches = hit == null ? float.IsNaN(actual) :
                float.IsFinite(actual) && Mathf.Abs(actual-expected) <= bound;
            if (!matches) mismatches++;
            samples.Add(new { row=pixel.y, column=pixel.x, actual, expected, projectionBias, bound, matches, nearest,
                nearest_either_face=matches?null:Nearest(camera,direction,true),
                physics_hit=Physics.Raycast(new Ray(frame.CameraPosition,direction),out var physicsHit,30)
                    ? physicsHit.collider.name : null,
                direction=new[]{direction.x,direction.y,direction.z},
                near=camera.nearClipPlane,far=camera.farClipPlane,
                projection=Enumerable.Range(0,16).Select(i=>camera.projectionMatrix[i]).ToArray() });
        }
        reports.Add(new { source, repeat, frame=Time.frameCount, capture_time=frame.CaptureTime,
            camera_position=new[]{frame.CameraPosition.x,frame.CameraPosition.y,frame.CameraPosition.z}, samples });
        return mismatches == 0;
    }

    static async Task CheckControls(List<object> reports)
    {
        var mount = new GameObject("Capture coherence camera control");
        var target = GameObject.CreatePrimitive(PrimitiveType.Cube);
        target.name = "Independent opaque depth control";
        Material material = null;
        try
        {
            mount.transform.position = new Vector3(-250, 10, -250);
            var sensor = mount.AddComponent<DroneRgbCamera>();
            sensor.ConfigureLens(64,48,60);
            sensor.SensorCamera.nearClipPlane = .001f;
            target.transform.localScale = new Vector3(2,2,.2f);
            material = new Material(Shader.Find("HDRP/Unlit"));
            material.SetColor("_UnlitColor", Color.red);
            target.GetComponent<Renderer>().sharedMaterial = material;
            bool controlsPassed = true;
            using (var raw = new RgbDepthCapture(sensor, .000001f,10000))
            using (var operational = new RgbDepthCapture(sensor, .2f,6))
            using (var clearRange = new RgbDepthCapture(sensor, .2f,6,reportClearRange:true))
            {
                foreach (float distance in new[] { 3f, 4f, .15f, 8f })
                {
                    target.transform.SetPositionAndRotation(mount.transform.position+Vector3.forward*distance,
                        Quaternion.Euler(0,distance==4?20:0,0));
                    await Acquire(() => {
                        var frame = raw.Capture(true);
                        var bounded = operational.Capture(false);
                        int column=32,row=24,index=row*64+column;
                        var local = new Vector3((column-31.5f)/(48/(2*Mathf.Tan(30*Mathf.Deg2Rad))),
                            -(row-23.5f)/(48/(2*Mathf.Tan(30*Mathf.Deg2Rad))),1);
                        var ray = new Ray(mount.transform.position,local.normalized);
                        // Analytic oriented plane on the cube's near face, independent of GPU/mesh queries.
                        var normal = target.transform.forward;
                        var surface = target.transform.position-normal*.1f;
                        float length=Vector3.Dot(surface-ray.origin,normal)/Vector3.Dot(ray.direction,normal);
                        float expected=(ray.GetPoint(length)-ray.origin).z;
                        float actual=frame.DepthMetres[index];
                        double predicted=PredictMetricDepth(expected,sensor.SensorCamera);
                        double bound=StaticToleranceMetres+Math.Abs(predicted-expected);
                        bool valid=expected>=.2f && expected<=6;
                        bool semantics=valid ? Mathf.Abs(bounded.DepthMetres[index]-expected)<=bound
                            : float.IsNaN(bounded.DepthMetres[index]);
                        bool aligned=frame.Rgb[index*3]>frame.Rgb[index*3+1]+10;
                        reports.Add(new { control="moving/rotating opaque box",distance,expected,actual,predicted,bound,semantics,aligned,
                            projection=Enumerable.Range(0,16).Select(i=>sensor.SensorCamera.projectionMatrix[i]).ToArray(),
                            near=sensor.SensorCamera.nearClipPlane,far=sensor.SensorCamera.farClipPlane });
                        if (!float.IsFinite(actual) || Mathf.Abs(actual-expected)>bound || !semantics || !aligned)
                            controlsPassed = false;
                    });
                }
                // Continuous PhysX motion exercises interpolated render transforms,
                // rather than comparing a future physics pose to the rendered one.
                target.transform.position = mount.transform.position+Vector3.forward*3;
                var body = target.AddComponent<Rigidbody>();
                body.isKinematic = true;
                body.useGravity = false;
                body.interpolation = RigidbodyInterpolation.Interpolate;
                target.AddComponent<CaptureSynchronizationMotion>();
                for (int repeat=0; repeat<6; repeat++)
                    await Acquire(() => {
                        var frame = raw.Capture(true);
                        float fy=48/(2*Mathf.Tan(30*Mathf.Deg2Rad));
                        var direction = new Vector3(.5f/fy,-.5f/fy,1).normalized;
                        var ray = new Ray(frame.CameraPosition,direction);
                        var normal = target.transform.forward;
                        var surface = target.transform.position-normal*.1f;
                        float length=Vector3.Dot(surface-ray.origin,normal)/Vector3.Dot(ray.direction,normal);
                        float expected=(ray.GetPoint(length)-ray.origin).z;
                        float actual=frame.DepthMetres[24*64+32];
                        double bound=StaticToleranceMetres+Math.Abs(PredictMetricDepth(expected,sensor.SensorCamera)-expected);
                        reports.Add(new {control="continuous interpolated motion",expected,actual,bound,
                            render_position=new[]{target.transform.position.x,target.transform.position.y,target.transform.position.z},
                            physics_position=new[]{body.position.x,body.position.y,body.position.z}});
                        if (!float.IsFinite(actual) || Mathf.Abs(actual-expected)>bound)
                            throw new Exception("Interpolated render pose/depth mismatch.");
                    });
                UnityEngine.Object.DestroyImmediate(target.GetComponent<CaptureSynchronizationMotion>());
                UnityEngine.Object.DestroyImmediate(body);
                target.transform.position=mount.transform.position+Vector3.right*10;
                await Acquire(() => {
                    var frame=raw.Capture(false);
                    var clear = clearRange.Capture(false);
                    if (!float.IsPositiveInfinity(clear.DepthMetres[24*64+32])) throw new Exception("Clear-range no-hit semantics changed.");
                    if (!float.IsNaN(frame.DepthMetres[24*64+32])) throw new Exception("No-surface control returned depth.");
                    reports.Add(new { control="genuine no-surface", passed=true });
                });
            }
            if (!controlsPassed) throw new Exception("Analytic controls failed; inspect retained measurements.");
        }
        finally
        {
            UnityEngine.Object.DestroyImmediate(target);
            UnityEngine.Object.DestroyImmediate(mount);
            if (material != null) UnityEngine.Object.DestroyImmediate(material);
        }
    }

    static async Task CheckCancellation(List<object> reports)
    {
        var scheduler = new RenderedCaptureScheduler();
        int calls=0;
        Action<Exception> fail = error => { throw error; };
        scheduler.Queue(() => calls++, () => true, fail);
        if (scheduler.Queue(() => calls++, () => true, fail)) throw new Exception("Periodic queue did not coalesce.");
        scheduler.Cancel();
        scheduler.Queue(() => calls++, () => false, fail); // Obsolete reset/view/owner identity.
        await Acquire(() => { });
        scheduler.Cancel();
        if (calls!=0) throw new Exception("Cancelled/obsolete work acquired data.");
        reports.Add(new { control="coalescing, cancellation and obsolete identity", passed=true });
    }
    static async Task CheckForward(WarehouseCourse course, List<object> reports)
    {
        var forward = course.drone.GetComponent<ForwardObstacleCamera>();
        var serialized = new SerializedObject(forward);
        bool originalPhysics = serialized.FindProperty("physicsDepthOnly").boolValue;
        var renderers = course.drone.GetComponentsInChildren<Renderer>();
        var flags = renderers.Select(renderer => renderer.forceRenderingOff).ToArray();
        try
        {
            var physics = forward.CaptureObservation();
            if (physics.Rgb != null) throw new Exception("Physics-only navigation invented RGB.");
            serialized.FindProperty("physicsDepthOnly").boolValue = false;
            serialized.ApplyModifiedPropertiesWithoutUndo();
            string request = Newtonsoft.Json.JsonConvert.SerializeObject(new {
                session=course.UnitySessionId, session_started_ms=DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
                reset_sequence=course.ResetSequence, request_number=0, view_index=4
            });
            if (!forward.ApplyViewRequest(request)) throw new Exception("Fixture view request was rejected.");
            forward.PrepareRenderedObservation();
            var sensor=course.drone.transform.Find(ForwardObstacleCamera.MountName).GetComponent<DroneRgbCamera>();
            using (var visible = new RgbDepthCapture(sensor,.000001f,10000))
                await Acquire(() => {
                    var before = visible.Capture(true);
                    var bundle = forward.CaptureObservation();
                    var after = visible.Capture(false);
                    if (bundle.Rgb == null || bundle.Rgb.data.Length != 320*240*3)
                        throw new Exception("Optional rendered navigation did not capture RGB.");
                    int changed=before.Rgb.Where((value,index)=>value!=bundle.Rgb.data[index]).Count();
                    bool restored=before.DepthMetres.Zip(after.DepthMetres,
                        (first,second)=>first.Equals(second)).All(equal=>equal);
                    for (int i=0;i<renderers.Length;i++)
                        if (renderers[i].forceRenderingOff != flags[i])
                            throw new Exception("Optional body masking leaked visibility state.");
                    reports.Add(new { control="default physics and optional rendered navigation",
                        masked_rgb_bytes_changed=changed, unmasked_depth_restored=restored });
                    if (changed==0 || !restored)
                        throw new Exception("Per-capture own-body visibility was ineffective or not restored.");
                });
        }
        finally
        {
            // OnDisable owns property-block and capture resource restoration.
            forward.enabled = true;
            forward.enabled = false;
            serialized.Update();
            serialized.FindProperty("physicsDepthOnly").boolValue = originalPhysics;
            serialized.ApplyModifiedPropertiesWithoutUndo();
        }
    }

    const string LifecycleKey = "Drone.CaptureSynchronizationLifecycle";

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void DisableLifecycleNetwork()
    {
        if (SessionState.GetBool(LifecycleKey,false))
            Unity.Robotics.ROSTCPConnector.ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }

    public static async Task<string> RunSchedulerLifecycle(string output)
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Stop Play first.");
        bool enteredEditMode = false;
        Action<PlayModeStateChange> modeChanged = state => {
            if (state == PlayModeStateChange.EnteredEditMode) enteredEditMode = true;
        };
        EditorApplication.playModeStateChanged += modeChanged;
        bool background=Application.runInBackground;
        var scheduler = new RenderedCaptureScheduler();
        Camera[] cameras = null;
        bool[] enabled = null;
        try
        {
            SessionState.SetBool(LifecycleKey,true);
            Application.runInBackground = true;
            EditorApplication.isPlaying = true;
            await Until(() => EditorApplication.isPlaying && Time.frameCount>3);
            cameras = UnityEngine.Object.FindObjectsByType<Camera>();
            enabled = cameras.Select(camera=>camera.enabled).ToArray();
            foreach (var camera in cameras) camera.enabled=false;
            Exception failure=null;
            int calls=0;
            scheduler.Queue(() => calls++,()=>EditorApplication.isPlaying,error=>failure=error);
            await Until(()=>failure!=null,5);
            if (!(failure is TimeoutException) || calls!=0 || scheduler.IsPending)
                throw new Exception("Missing-render work was not retired visibly.");
            for (int i=0;i<cameras.Length;i++) cameras[i].enabled=enabled[i];
            await Acquire(()=>calls++);
            if(calls!=1) throw new Exception("Rendering did not recover after a missing opportunity.");
            scheduler.Queue(()=>calls++,()=>true,error=>{throw error;});
            scheduler.Cancel();
            await Acquire(()=>{});
            if(calls!=1) throw new Exception("Cancelled work ran after rendering resumed.");
            Directory.CreateDirectory(output);
            File.WriteAllText(Path.Combine(output,"scheduler-lifecycle.json"),
                Newtonsoft.Json.JsonConvert.SerializeObject(new {
                    passed=true, timeout_s=2, missing_render_retired=true,
                    resumed_capture_count=calls, source_hashes=SourceHashes()
                },Newtonsoft.Json.Formatting.Indented));
            return "Missing-render timeout, recovery and cancellation passed.";
        }
        finally
        {
            scheduler.Cancel();
            if(cameras!=null)
                for(int i=0;i<cameras.Length;i++) if(cameras[i]!=null) cameras[i].enabled=enabled[i];
            SessionState.SetBool(LifecycleKey,false);
            EditorApplication.isPlaying=false;
            try { await Until(()=>enteredEditMode,15); }
            finally
            {
                EditorApplication.playModeStateChanged -= modeChanged;
                Application.runInBackground=background;
            }
        }
    }

    static Dictionary<string,string> SourceHashes()
    {
        string unity = Path.GetDirectoryName(Application.dataPath);
        var paths = new[] {
            "Assets/Scripts/Sensors/RenderedCaptureScheduler.cs",
            "Assets/Scripts/Sensors/RgbDepthCapture.cs",
            "Assets/Scripts/Sensors/ForwardObstacleCamera.cs",
            "Assets/Scripts/ROS/DroneCameraPublisher.cs",
            "Assets/Editor/StudySensorCaptureVerification.cs",
            "Assets/Editor/CaptureSynchronizationVerification.cs",
            "Assets/Scenes/TwoWarehouseDelivery.unity"
        };
        using (var hash = System.Security.Cryptography.SHA256.Create())
            return paths.ToDictionary(path=>path,path=>BitConverter.ToString(
                hash.ComputeHash(File.ReadAllBytes(Path.Combine(unity,path)))).Replace("-","").ToLowerInvariant());
    }

    // Perspective matrix rounding matters with the study's 1 mm near plane.
    // Predict that numerical bias independently from the recorded CPU projection;
    // retain both geometric error and the declared allowance in every report.
    static double PredictMetricDepth(double opticalZ, Camera camera)
    {
        var projection = camera.projectionMatrix;
        double reversedDepth = (1.0 + projection[2,2]) / 2 - projection[2,3] / (2 * opticalZ);
        return 1 / (reversedDepth * (1.0/camera.nearClipPlane - 1.0/camera.farClipPlane)
            + 1.0/camera.farClipPlane);
    }

    sealed class MeshHit
    {
        public string renderer, mesh, material, shader;
        public int submesh, triangle;
        public float distance_m, optical_z_m;
        public bool static_batch, back_face;
    }

    static string PathOf(Transform transform)
    {
        return transform.parent == null ? transform.name : PathOf(transform.parent) + "/" + transform.name;
    }

    static MeshHit Nearest(Camera camera, Vector3 direction, bool includeBackfaces = false)
    {
        var ray = new Ray(camera.transform.position, direction);
        float nearest = float.PositiveInfinity;
        MeshHit result = null;
        foreach (var filter in UnityEngine.Object.FindObjectsByType<MeshFilter>())
        {
            var renderer = filter.GetComponent<MeshRenderer>();
            if (filter.sharedMesh == null || renderer == null || !renderer.enabled ||
                !renderer.gameObject.activeInHierarchy || renderer.forceRenderingOff ||
                renderer.shadowCastingMode == ShadowCastingMode.ShadowsOnly ||
                (camera.cullingMask & (1 << renderer.gameObject.layer)) == 0 ||
                !renderer.bounds.IntersectRay(ray)) continue;

            using (var array = MeshUtility.AcquireReadOnlyMeshData(filter.sharedMesh))
            using (var vertices = new Unity.Collections.NativeArray<Vector3>(array[0].vertexCount,
                Unity.Collections.Allocator.Temp))
            {
                var data = array[0];
                data.GetVertices(vertices);
                // Static batching bakes vertices and assigns each renderer only
                // part of the combined mesh; the Transform matrix is then wrong.
                var matrix = renderer.localToWorldMatrix;
                var materials = renderer.sharedMaterials;
                int firstSubmesh = renderer.isPartOfStaticBatch ? renderer.subMeshStartIndex : 0;
                for (int slot = 0; slot < materials.Length; slot++)
                {
                    int submesh = firstSubmesh + slot;
                    if (submesh >= data.subMeshCount) continue;
                    var descriptor = data.GetSubMesh(submesh);
                    if (descriptor.topology != MeshTopology.Triangles) continue;
                    var material = materials[slot];
                    bool doubleSided = material != null && material.HasProperty("_DoubleSidedEnable") &&
                        material.GetFloat("_DoubleSidedEnable") != 0;
                    for (int offset = descriptor.indexStart;
                        offset < descriptor.indexStart + descriptor.indexCount; offset += 3)
                    {
                        int Index(int index) => data.indexFormat == IndexFormat.UInt16
                            ? data.GetIndexData<ushort>()[index] + descriptor.baseVertex
                            : (int)data.GetIndexData<uint>()[index] + descriptor.baseVertex;
                        var a = matrix.MultiplyPoint3x4(vertices[Index(offset)]);
                        var b = matrix.MultiplyPoint3x4(vertices[Index(offset+1)]);
                        var c = matrix.MultiplyPoint3x4(vertices[Index(offset+2)]);
                        if (!Intersect(ray, a, b, c, includeBackfaces || doubleSided,
                            out float distance, out bool backFace) || distance >= nearest) continue;
                        float opticalZ = camera.WorldToViewportPoint(ray.GetPoint(distance)).z;
                        if (opticalZ < camera.nearClipPlane || opticalZ > camera.farClipPlane) continue;
                        nearest = distance;
                        result = new MeshHit {
                            renderer = PathOf(renderer.transform), mesh = filter.sharedMesh.name,
                            submesh = submesh, triangle = (offset-descriptor.indexStart)/3,
                            distance_m = distance, optical_z_m = opticalZ,
                            material = material == null ? null : material.name,
                            shader = material == null ? null : material.shader.name,
                            static_batch = renderer.isPartOfStaticBatch, back_face = backFace
                        };
                    }
                }
            }
        }
        return result;
    }

    static bool Intersect(Ray ray, Vector3 a, Vector3 b, Vector3 c, bool doubleSided,
        out float distance, out bool backFace)
    {
        distance = 0;
        var firstEdge = b-a;
        var secondEdge = c-a;
        var cross = Vector3.Cross(ray.direction,secondEdge);
        float determinant = Vector3.Dot(firstEdge,cross);
        backFace = determinant < 0;
        if (doubleSided ? Mathf.Abs(determinant)<1e-9f : determinant<1e-9f) return false;
        var delta = ray.origin-a;
        float u = Vector3.Dot(delta,cross)/determinant;
        if (u<0 || u>1) return false;
        var secondCross = Vector3.Cross(delta,firstEdge);
        float v = Vector3.Dot(ray.direction,secondCross)/determinant;
        if (v<0 || u+v>1) return false;
        distance = Vector3.Dot(secondEdge,secondCross)/determinant;
        return distance >= 0;
    }
}

/// <summary>Isolated verification motion; never attached to the aircraft or used by navigation.</summary>
public sealed class CaptureSynchronizationMotion : MonoBehaviour
{
    Vector3 origin;
    Rigidbody body;
    void Awake() { origin=transform.position; body=GetComponent<Rigidbody>(); }
    void FixedUpdate()
    {
        float phase=Time.fixedTime;
        body.MovePosition(origin+new Vector3(Mathf.Sin(phase)*.2f,0,Mathf.Cos(phase)*.2f));
        body.MoveRotation(Quaternion.Euler(0,Mathf.Sin(phase)*20,0));
    }
}
