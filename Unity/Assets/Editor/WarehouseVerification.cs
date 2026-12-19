using System;
using System.IO;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Independent physical recorder for the actual ROS warehouse run; supplies no route.</summary>
[InitializeOnLoad]
public static class WarehouseVerification
{
    const string Running="WarehouseVerification.Running";
    const string Pending="WarehouseVerification.Pending";
    const double QuietSeconds=10;
    static double next, arrivedSince, quietSince;
    static WarehouseVerification()
    {
        EditorApplication.update += Tick;
        if(SessionState.GetString(Pending,"")!="") WaitForCompiler();
    }

    public static void ValidateScene()
    {
        EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
        foreach (var root in UnityEngine.SceneManagement.SceneManager.GetActiveScene().GetRootGameObjects())
        foreach (var child in root.GetComponentsInChildren<Transform>(true))
            if (GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(child.gameObject)>0)
                throw new InvalidOperationException("Missing script: "+child.name);
        var course=UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        if (!course || !course.drone || !course.package || !course.drone.packageMount || !course.drone.gripper)
            throw new InvalidOperationException("Warehouse package wiring is incomplete.");
        Debug.Log("WAREHOUSE_SCENE_VALIDATED");
    }

    public static void Begin() => BeginWhenSettled("run");
    public static void Smoke() => BeginWhenSettled("smoke");

    // Packages can recompile just after startup, and a script reload during Play breaks the
    // run. Wait, across reloads, until compiling has stopped before entering Play.
    static void BeginWhenSettled(string kind)
    {
        SessionState.SetString(Pending,kind);
        WaitForCompiler();
    }

    static void WaitForCompiler()
    {
        quietSince=EditorApplication.timeSinceStartup;
        EditorApplication.update-=PlayWhenSettled;
        EditorApplication.update+=PlayWhenSettled;
    }

    static void PlayWhenSettled()
    {
        if(EditorApplication.isCompiling || EditorApplication.isUpdating)
            quietSince=EditorApplication.timeSinceStartup;
        if(EditorApplication.timeSinceStartup-quietSince<QuietSeconds) return;
        EditorApplication.update-=PlayWhenSettled;
        bool smoke=SessionState.GetString(Pending,"")=="smoke";
        SessionState.EraseString(Pending);
        try { BeginRun(smoke); }
        catch(Exception error)
        {
            Debug.LogException(error);
            if(Application.isBatchMode) EditorApplication.Exit(1);
        }
    }

    /// <summary>Exercise the production cell query in an isolated, unsaved scene.</summary>
    public static void ValidateOccupancy()
    {
        if (EditorApplication.isPlaying)
            throw new InvalidOperationException("Occupancy controls require Edit Mode.");
        var original = UnityEngine.SceneManagement.SceneManager.GetActiveScene();
        if (original.isDirty || string.IsNullOrEmpty(original.path))
            throw new InvalidOperationException("Save the active scene before occupancy controls.");
        string originalPath = original.path;
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        try
        {
            var owner = new GameObject("Owned assembly");
            var publisher = owner.AddComponent<LocalOccupancyPublisher>();
            RequireCell(publisher, Vector3.zero, false, "empty cell");
            var owned = GameObject.CreatePrimitive(PrimitiveType.Cube);
            owned.transform.SetParent(owner.transform, false);
            Physics.SyncTransforms();
            RequireCell(publisher, Vector3.zero, false, "self exclusion");
            UnityEngine.Object.DestroyImmediate(owned);

            var obstacle = GameObject.CreatePrimitive(PrimitiveType.Cube);
            obstacle.name = "External resting package";
            Physics.SyncTransforms();
            RequireCell(publisher, Vector3.zero, true, "external package interior");
            obstacle.GetComponent<BoxCollider>().isTrigger = true;
            RequireCell(publisher, Vector3.zero, false, "trigger exclusion");
            obstacle.GetComponent<BoxCollider>().isTrigger = false;
            obstacle.transform.localScale = new Vector3(.01f, 1, 1);
            obstacle.transform.position = new Vector3(.12f, 0, 0);
            Physics.SyncTransforms();
            RequireCell(publisher, Vector3.zero, true, "thin wall at cell boundary");
            obstacle.transform.position = new Vector3(.14f, 0, 0);
            Physics.SyncTransforms();
            RequireCell(publisher, Vector3.zero, false, "outside cell boundary");

            obstacle.transform.position = Vector3.zero;
            obstacle.transform.localScale = Vector3.one * 2;
            var mesh = obstacle.GetComponent<MeshFilter>().sharedMesh;
            UnityEngine.Object.DestroyImmediate(obstacle.GetComponent<BoxCollider>());
            var meshCollider = obstacle.AddComponent<MeshCollider>();
            meshCollider.sharedMesh = mesh;
            meshCollider.convex = true;
            Physics.SyncTransforms();
            RequireCell(publisher, Vector3.zero, true, "convex closed-mesh interior");
            meshCollider.convex = false;
            Physics.SyncTransforms();
            bool nonconvexInterior = publisher.CellOccupied(Vector3.zero);
            RequireCell(publisher, new Vector3(1, 0, 0), true, "nonconvex mesh surface");
            Debug.Log("WAREHOUSE_OCCUPANCY_VALIDATED: empty, self, trigger, package, thin wall, " +
                "boundary, convex interior, mesh surface; nonconvex interior occupied=" + nonconvexInterior);
        }
        finally
        {
            EditorSceneManager.OpenScene(originalPath);
        }
    }

    static void RequireCell(LocalOccupancyPublisher publisher, Vector3 center, bool expected, string label)
    {
        if (publisher.CellOccupied(center) != expected)
            throw new InvalidOperationException("Occupancy control failed: " + label);
    }

    static void BeginRun(bool smoke)
    {
        SessionState.SetBool("WarehouseVerification.Smoke",smoke);
        ValidateScene();
        if(smoke) EditorApplication.ExecuteMenuItem("Window/General/Game");
        string output=Output;
        Directory.CreateDirectory(output);
        if(File.Exists(Path.Combine(output,"physical.jsonl")))
            throw new InvalidOperationException("Use a new verification output folder.");
        SessionState.SetFloat("WarehouseVerification.Start",(float)EditorApplication.timeSinceStartup);
        SessionState.SetBool(Running,true);
        EditorApplication.isPlaying=true;
    }

    static string Output => Environment.GetEnvironmentVariable("WAREHOUSE_VERIFY_OUTPUT") ??
        Path.GetFullPath(Path.Combine(Application.dataPath,"../../ROS1/build/milestone2/live"));

    [Serializable]
    class Sample
    {
        public double stamp;
        public Vector3 position;
        public bool attached,contact;
        public string trajectory;
    }

    [Serializable]
    class Status { public bool stopped; public int queued_segments; }

    static void Tick()
    {
        if(!SessionState.GetBool(Running,false) || !EditorApplication.isPlaying ||
            EditorApplication.timeSinceStartup<next) return;
        // Record each available rendered frame: a 100 ms sample can span a
        // confirmed axial turn at higher speeds and resemble diagonal motion.
        next=EditorApplication.timeSinceStartup+.01;
        var course=UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        if(course==null)return;
        var view=UnityEngine.Object.FindAnyObjectByType<WarehouseCourseViews>();
        if(view!=null) { view.ConfigureRecordingRendering(); view.SelectView(1); view.GetComponent<Camera>().farClipPlane=25; }
        Application.runInBackground=true;
        QualitySettings.vSyncCount=0;
        Application.targetFrameRate=60;
        var commands=course.GetComponent<DroneCommandSubscriber>();
        var position=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        File.AppendAllText(Path.Combine(Output,"physical.jsonl"),JsonUtility.ToJson(new Sample {
            stamp=DroneTelemetryPublisher.UtcSeconds(),position=position,
            attached=course.drone.HasPackage,contact=course.CollisionObserved,
            trajectory=commands.TrajectoryStatusJson(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()) })+"\n");
        var status=JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds()));
        if(SessionState.GetBool("WarehouseVerification.Smoke",false))
        {
            if(course.drone.HasPackage && File.Exists(Path.Combine(Output,"camera.json")))
            {
                CheckProtocol(course,commands);
                var snapshot=course.GetComponent<LocalOccupancyPublisher>().Capture();
                File.WriteAllText(Path.Combine(Output,"occupancy.json"),JsonUtility.ToJson(snapshot));
                int reset=course.ResetSequence;
                if(!course.drone.DropPackage() || course.drone.HasPackage ||
                    !course.package.GetComponent<Rigidbody>().useGravity || course.package.GetComponent<Rigidbody>().isKinematic)
                    throw new InvalidOperationException("Package release did not restore dynamics.");
                course.ResetTrial();
                if(course.ResetSequence!=reset+1 || course.drone.HasPackage)
                    throw new InvalidOperationException("Physical reset did not retire ownership.");
                File.WriteAllText(Path.Combine(Output,"result.txt"),"SMOKE_PASSED: scene, RGB-D, protocol, attachment, release and reset");
                SessionState.SetBool(Running,false);
                EditorApplication.isPlaying=false;
                EditorApplication.delayCall+=()=>EditorApplication.Exit(0);
            }
            if(EditorApplication.timeSinceStartup-SessionState.GetFloat("WarehouseVerification.Start",0)>45)
            {
                File.WriteAllText(Path.Combine(Output,"result.txt"),"SMOKE_FAILED: camera timeout");
                SessionState.SetBool(Running,false);
                EditorApplication.Exit(1);
            }
            return;
        }
        bool atGoal=Vector3.Distance(position,new Vector3(34,119.5f,2.8f))<.05f &&
            status.stopped && status.queued_segments==0 && course.drone.HasPackage;
        arrivedSince=atGoal ? (arrivedSince==0 ? EditorApplication.timeSinceStartup : arrivedSince) : 0;
        bool arrived=arrivedSince>0 && EditorApplication.timeSinceStartup-arrivedSince>2;
        bool timeout=EditorApplication.timeSinceStartup-SessionState.GetFloat("WarehouseVerification.Start",0)>660;
        if(course.CollisionObserved || arrived || timeout)
        {
            string result=course.CollisionObserved ? "CONTACT: "+course.ContactName : arrived ? "ARRIVED" : "TIMEOUT";
            File.WriteAllText(Path.Combine(Output,"result.txt"),result);
            SessionState.SetBool(Running,false);
            EditorApplication.isPlaying=false;
            EditorApplication.delayCall+=()=>EditorApplication.Exit(arrived && !course.CollisionObserved ? 0 : 1);
        }
    }
    [Serializable]
    class ProbeCommand
    {
        public string session;
        public int reset_sequence,sequence;
        public bool stop,restart,steering;
        public long issued_ms,expires_ms;
        public float speed=.4f;
        public string profile;
        public float duration, start_speed, end_speed, maximum_speed;
        public Vector3 start,end;
    }

    /// <summary>Focused physical executor check in a fresh Play session, without ROS movement.</summary>
    public static void ValidateSpeedProfile()
    {
        if (!EditorApplication.isPlaying) throw new InvalidOperationException("Requires Play Mode.");
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var commands = course.GetComponent<DroneCommandSubscriber>();
        commands.ResetForTrial();
        long now = DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        Vector3 start = DroneRosFrames.ToRosWorld(course.drone.transform.position);
        var packet = new ProbeCommand { session=course.UnitySessionId, reset_sequence=course.ResetSequence,
            sequence=1, stop=true };
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now);
        packet.stop=false; packet.restart=true; packet.sequence=2;
        packet.issued_ms=now; packet.expires_ms=now+200;
        packet.start=start; packet.end=start+new Vector3(0,.0032f,0);
        packet.speed=.08f; packet.profile="linear_speed_v1"; packet.duration=.08f;
        packet.start_speed=0; packet.end_speed=.08f; packet.maximum_speed=2;
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now);
        commands.AdvanceTrajectory(.04f, now+40);
        Vector3 halfway=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        if (Mathf.Abs(halfway.y-start.y-.0008f)>.00001f || course.CollisionObserved)
            throw new InvalidOperationException("Acceleration integration or sweep failed.");
        commands.AdvanceTrajectory(.04f, now+80);
        if (Vector3.Distance(DroneRosFrames.ToRosWorld(course.drone.transform.position),packet.end)>.00001f)
            throw new InvalidOperationException("Ramp endpoint mismatch.");
        if (!JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now+80)).stopped)
            throw new InvalidOperationException("Missing ramp continuation did not require reanchoring.");
        packet.stop=true; packet.sequence=3;
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now+80);
        Vector3 stopped=course.drone.transform.position;
        commands.AdvanceTrajectory(.5f, now+90);
        if (course.drone.transform.position!=stopped)
            throw new InvalidOperationException("Emergency STOP moved.");
        packet.stop=false; packet.restart=true; packet.sequence=4;
        packet.start=DroneRosFrames.ToRosWorld(stopped); packet.end=packet.start+new Vector3(0,.0032f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now+90);
        commands.AdvanceTrajectory(.1f, now+201);
        if (course.drone.transform.position!=stopped)
            throw new InvalidOperationException("Expired ramp moved.");
        Debug.Log("WAREHOUSE_SPEED_PROFILE_VALIDATED: ramp, endpoint, sweep, STOP, expiry");
    }

    static void CheckProtocol(WarehouseCourse course,DroneCommandSubscriber commands)
    {
        long now=DateTimeOffset.UtcNow.ToUnixTimeMilliseconds();
        Vector3 start=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        var packet=new ProbeCommand { session=course.UnitySessionId,reset_sequence=course.ResetSequence,
            sequence=1,stop=true };
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        packet.stop=false;packet.restart=true;packet.sequence=2;
        packet.issued_ms=now;packet.expires_ms=now+100;
        packet.start=start;packet.end=start+new Vector3(0,.01f,0);
        packet.session="wrong-session";
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(!JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).stopped)
            throw new InvalidOperationException("Wrong-session motion was admitted.");
        packet.session=course.UnitySessionId;
        packet.sequence=3;
        packet.end=start+new Vector3(.01f,.01f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(!JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).stopped)
            throw new InvalidOperationException("Diagonal motion was admitted.");
        packet.sequence=4;packet.stop=true;
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        packet.sequence=5;packet.stop=false;packet.end=start+new Vector3(0,.01f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).queued_segments!=1)
            throw new InvalidOperationException("Valid axial restart was rejected.");
        commands.AdvanceTrajectory(.1f,now+201);
        if(course.drone.transform.position!=DroneRosFrames.FromRos(start) ||
            !JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now+201)).stopped)
            throw new InvalidOperationException("Expired segment moved the drone.");
        CheckSteering(course,commands,now+201);
        commands.ResetForTrial();
    }

    /// <summary>PPO steering: level diagonals chain only with each other, never with axial moves.</summary>
    static void CheckSteering(WarehouseCourse course,DroneCommandSubscriber commands,long now)
    {
        commands.ResetForTrial();
        Vector3 start=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        var packet=new ProbeCommand { session=course.UnitySessionId,reset_sequence=course.ResetSequence,
            sequence=1,stop=true };
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        packet.stop=false;packet.restart=true;packet.steering=true;packet.sequence=2;
        packet.issued_ms=now;packet.expires_ms=now+100;
        packet.start=start;packet.end=start+new Vector3(.007f,.007f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).queued_segments!=1)
            throw new InvalidOperationException("Level steering diagonal was rejected.");
        packet.restart=false;packet.sequence=3;
        packet.start=packet.end;packet.end=packet.start+new Vector3(.01f,-.002f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).queued_segments!=2)
            throw new InvalidOperationException("Steering continuation was rejected.");
        packet.steering=false;packet.sequence=4;
        packet.start=packet.end;packet.end=packet.start+new Vector3(.01f,0,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(!JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).stopped)
            throw new InvalidOperationException("Axial segment joined a steering chain without a stop.");
        packet.sequence=5;packet.stop=true;
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        packet.sequence=6;packet.stop=false;packet.restart=true;packet.steering=true;
        packet.start=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        packet.end=packet.start+new Vector3(.007f,.007f,.01f);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(!JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).stopped)
            throw new InvalidOperationException("Climbing steering segment was admitted.");
    }

}
