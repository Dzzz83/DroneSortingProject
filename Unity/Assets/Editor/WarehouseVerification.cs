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
    static DroneCommandSubscriber observedCommands;
    static readonly System.Collections.Generic.List<DroneCommandSubscriber.Rejection> rejections = new();

    static void ObserveRejections(DroneCommandSubscriber commands)
    {
        if (observedCommands == commands) return;
        if (observedCommands != null) observedCommands.Rejected -= rejections.Add;
        observedCommands = commands;
        commands.Rejected += rejections.Add;
    }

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
    public static void ValidateMotion() => BeginWhenSettled("motion");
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
        SessionState.SetBool("WarehouseVerification.Motion", SessionState.GetString(Pending,"")=="motion");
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
        rejections.Clear();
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
        public int frame, gc_collections;
        public float frame_seconds;
        public Vector3 position;
        public bool attached,contact;
        public string trajectory;
    }

    [Serializable]
    class Status
    {
        public bool stopped;
        public int queued_segments, rejection_count, first_rejected_sequence;
        public string first_rejection_reason;
    }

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
        ObserveRejections(commands);
        var trajectory = commands.TrajectoryStatusJson(DateTimeOffset.UtcNow.ToUnixTimeMilliseconds());
        var position=DroneRosFrames.ToRosWorld(course.drone.transform.position);
        File.AppendAllText(Path.Combine(Output,"physical.jsonl"),JsonUtility.ToJson(new Sample {
            stamp=DroneTelemetryPublisher.UtcSeconds(),position=position,
            frame=Time.frameCount, frame_seconds=Time.unscaledDeltaTime, gc_collections=GC.CollectionCount(0),
            attached=course.drone.HasPackage,contact=course.CollisionObserved,
            trajectory=trajectory })+"\n");
        var status=JsonUtility.FromJson<Status>(trajectory);
        if (SessionState.GetBool("WarehouseVerification.Motion", false))
        {
            if (!course.drone.HasPackage &&
                EditorApplication.timeSinceStartup - SessionState.GetFloat("WarehouseVerification.Start", 0) < 30)
                return;
            SessionState.SetBool(Running, false);
            try
            {
                if (!course.drone.HasPackage) throw new InvalidOperationException("Missing loaded fixture");
                CheckRejectionHistory(course, commands);
                CheckProtocol(course, commands);
                CheckConstantMotion(course, commands);
                Debug.Log("WAREHOUSE_CONSTANT_MOTION_VALIDATED");
                EditorApplication.Exit(0);
            }
            catch (Exception error)
            {
                Debug.LogException(error);
                EditorApplication.Exit(1);
            }
            return;
        }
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
        // The recorded scene and ROS destination must agree after yard edits.
        Vector3 dropoff = DroneRosFrames.ToRosWorld(course.deliveryVolume.transform.position);
        dropoff.z = 2.8f;
        bool atGoal=Vector3.Distance(position,dropoff)<.05f &&
            status.stopped && status.queued_segments==0 && course.drone.HasPackage;
        arrivedSince=atGoal ? (arrivedSince==0 ? EditorApplication.timeSinceStartup : arrivedSince) : 0;
        bool arrived=arrivedSince>0 && EditorApplication.timeSinceStartup-arrivedSince>2;
        bool timeout=EditorApplication.timeSinceStartup-SessionState.GetFloat("WarehouseVerification.Start",0)>660;
        if(course.CollisionObserved || arrived || timeout)
        {
            string result=course.CollisionObserved ? "CONTACT: "+course.ContactName : arrived ? "ARRIVED" : "TIMEOUT";
            File.WriteAllLines(Path.Combine(Output, "rejections.jsonl"),
                rejections.ConvertAll(failure => JsonUtility.ToJson(failure)));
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
        public bool stop,restart,steering,dynamic,emergency;
        public long issued_ms,expires_ms;
        public float speed=.4f;
        public string profile;
        public float duration, start_speed, end_speed, maximum_speed;
        public Vector3 start,end;
    }

    // Run only in a disposable Play session. The last test deliberately intersects a wall.
    static void CheckConstantMotion(WarehouseCourse course, DroneCommandSubscriber commands)
    {
        const long now = 10000;
        Vector3 Position() => DroneRosFrames.ToRosWorld(course.drone.transform.position);
        var packet = new ProbeCommand { session = course.UnitySessionId, reset_sequence = course.ResetSequence,
            speed = 2f, issued_ms = now, expires_ms = now + 200 };
        void Send() => commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now);
        void Stop()
        {
            packet.stop = true;
            packet.sequence++;
            Send();
            packet.stop = false;
            packet.restart = true;
            packet.end = Position();
        }
        void Move(Vector3 delta)
        {
            packet.start = packet.end;
            packet.end += delta;
            packet.steering = !packet.emergency && delta.z == 0;
            packet.sequence++;
            Send();
            packet.restart = false;
        }
        void Expect(Vector3 expected, bool stopped)
        {
            var state = JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now));
            if (Vector3.Distance(Position(), expected) > .00002f || state.stopped != stopped ||
                (stopped && state.queued_segments != 0))
                throw new InvalidOperationException($"Motion mismatch at {packet.sequence}: {Position():F6} vs {expected:F6}");
        }

        Vector3 origin = Position();
        Stop();
        Move(new Vector3(.06f, 0, 0));
        Send(); // Duplicate sequence cannot add another leg or cancel this one.
        Move(new Vector3(.03f, .04f, 0));
        Move(new Vector3(-.05f, .05f, 0));
        commands.AdvanceTrajectory(.04f, now + 40);
        Expect(origin + new Vector3(.072f, .016f, 0), false);
        commands.AdvanceTrajectory(.03f, now + 70);
        Expect(origin + new Vector3(.09f, .04f, 0) + new Vector3(-1,1,0).normalized * .03f, false);
        commands.AdvanceTrajectory(.04f, now + 110);
        Vector3 end = packet.end;
        Expect(end, true);
        Move(Vector3.right * .03f);
        commands.AdvanceTrajectory(.03f, now + 140);
        Expect(end, true);
        Stop();
        Move(Vector3.forward * .04f);
        commands.AdvanceTrajectory(.03f, now + 170);
        Expect(packet.end, true);
        if (course.CollisionObserved || !course.drone.HasPackage)
            throw new InvalidOperationException("Unexpected contact or load loss");

        Stop();
        Vector3 anchor = Position();
        Move(Vector3.right * .03f);
        packet.sequence++; // Missing connector.
        Move(Vector3.right * .03f);
        Expect(anchor, true);
        Stop();
        Move(Vector3.right * .03f);
        Move(Vector3.forward * .03f);
        Expect(anchor, true);

        Stop();
        packet.dynamic = true;
        Move(Vector3.right * .00000064f); // Collapses at warehouse coordinates.
        Expect(anchor, true);
        Stop();
        Move(Vector3.right * .000008f);
        Vector3 corner = packet.end;
        Move(Vector3.up * .04f);
        commands.AdvanceTrajectory(.01f, now + 10);
        if (Position().x != corner.x || Position().y <= anchor.y)
            throw new InvalidOperationException("Lost a representable corner.");
        Stop();
        anchor = Position();
        packet.speed = .5f;
        Move(Vector3.right * .02f);
        packet.speed = 2f;
        Move(Vector3.up * .08f);
        commands.AdvanceTrajectory(.06f, now + 60);
        Expect(anchor + new Vector3(.02f, .04f, 0), false);
        Stop(); // Interrupt the turn and restart only from the measured pose.
        anchor = Position();
        commands.AdvanceTrajectory(.1f, now + 160);
        Expect(anchor, true);
        packet.emergency = true;
        Move(new Vector3(.06f, 0, .08f));
        commands.AdvanceTrajectory(.025f, now + 25);
        Expect(anchor + new Vector3(.03f, 0, .04f), false);
        Stop();
        anchor = Position();
        packet.speed = 2.01f;
        Move(Vector3.right * .04f);
        Expect(anchor, true);
        Stop();
        packet.speed = .1f;
        Move(Vector3.right * .04f); // Cannot finish before expiry.
        Expect(anchor, true);
        if (course.CollisionObserved || !course.drone.HasPackage)
            throw new InvalidOperationException("Shared motion lost the load or made contact");
        packet.speed = 2f;
        float right = 0;
        foreach (var box in course.GetComponent<LocalOccupancyPublisher>().Geometry())
            right = Mathf.Max(right, box.bounds[3]);
        var wall = GameObject.CreatePrimitive(PrimitiveType.Cube);
        wall.transform.localScale = new Vector3(.01f, 5, 5);
        wall.transform.position = course.drone.transform.position + Vector3.right * (right + .03f);
        Stop();
        Move(new Vector3(.08f, 0, .06f));
        commands.AdvanceTrajectory(.05f, now + 190);
        Expect(anchor, true);
        if (!course.CollisionObserved || course.ContactName != wall.name)
            throw new InvalidOperationException("Physical sweep failed to detect the wall");
        course.ResetTrial();
        Expect(DroneRosFrames.ToRosWorld(course.drone.transform.position), true);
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

    // Model the burst delivered in a single Update after a slow frame.
    static void CheckRejectionHistory(WarehouseCourse course, DroneCommandSubscriber commands)
    {
        const long issued = 10000;
        var origin = DroneRosFrames.ToRosWorld(course.drone.transform.position);
        foreach (int delay in new[] { 35, 80, 95, 155, 200 })
        {
            commands.ResetForTrial();
            int priorEvents = rejections.Count;
            long now = issued + delay;
            var packet = new ProbeCommand {
                session = course.UnitySessionId, reset_sequence = course.ResetSequence,
                sequence = 186, stop = true, dynamic = true, steering = true,
                speed = 2, issued_ms = issued, expires_ms = issued + 200, end = origin
            };
            void Send() => commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet), now);
            Send();
            packet.stop = false;
            for (int piece = 0; piece < 3; piece++)
            {
                packet.sequence++;
                packet.restart = piece == 0;
                packet.start = packet.end;
                packet.end += Vector3.right * .08f;
                Send();
            }
            Send(); // Duplicate delivery must not count twice.
            packet.stop = true;
            packet.sequence++;
            Send();
            var status = JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now));
            int expected = delay <= 80 ? 0 : delay == 95 ? 1 : delay == 155 ? 2 : 3;
            if (rejections.Count - priorEvents != expected ||
                !status.stopped || status.queued_segments != 0 || status.rejection_count != expected ||
                (expected > 0 && status.first_rejected_sequence != 190 - expected) ||
                (expected > 0 && status.first_rejection_reason !=
                    (delay == 200 ? "invalid_segment" : "invalid_shared_motion")))
                throw new InvalidOperationException($"Incorrect rejection history at {delay} ms.");
        }
        commands.ResetForTrial();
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
        var afterStop = JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now));
        if (afterStop.rejection_count != 1 || afterStop.first_rejected_sequence != 3 ||
            afterStop.first_rejection_reason != "invalid_chain")
            throw new InvalidOperationException("STOP hid the preceding rejected command.");
        packet.sequence=5;packet.stop=false;packet.end=start+new Vector3(0,.01f,0);
        commands.ApplyApprovedTrajectory(JsonUtility.ToJson(packet),now);
        if(JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now)).queued_segments!=1)
            throw new InvalidOperationException("Valid axial restart was rejected.");
        commands.AdvanceTrajectory(.1f,now+201);
        if(course.drone.transform.position!=DroneRosFrames.FromRos(start) ||
            !JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now+201)).stopped)
            throw new InvalidOperationException("Expired segment moved the drone.");
        var expired = JsonUtility.FromJson<Status>(commands.TrajectoryStatusJson(now+201));
        if (expired.rejection_count != 2 || expired.first_rejected_sequence != 3)
            throw new InvalidOperationException("Expiry lost the first rejection.");
        CheckSteering(course,commands,now+201);
        commands.ResetForTrial();
    }

    /// <summary>Shared steering: level diagonals chain only with each other, never with axial moves.</summary>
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
