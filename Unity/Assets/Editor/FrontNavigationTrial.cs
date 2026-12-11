using System;
using System.Collections;
using System.IO;
using DroneDelivery;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Isolated closed-loop experiment: Python chooses actions; Unity executes and observes.</summary>
[InitializeOnLoad]
public static class FrontNavigationTrial
{
    const string Running = "FrontNavigationTrial.Running";
    static IEnumerator routine;
    [Serializable] public sealed class Action
    {
        public int sequence;
        public string run, mode;
        public double expires;
        public float yaw, pitch;
        public Vector3 target;
    }
    [Serializable] sealed class Observation
    {
        public int sequence;
        public string run;
        public double stamp;
        public Vector3 root, forward;
        public bool loaded, contact;
        public string contact_name;
        public Vector3[] self_min, self_max;
        public bool initial_survey_clear;
        public float pitch_degrees;
        public RangeSource[] sources;
    }
    [Serializable] sealed class RangeSource
    {
        public string name, file, kind;
        public Vector3 origin;
        public double stamp;
    }
    sealed class RangeHead
    {
        public Transform mount;
        public string name;
        public bool camera;
    }
    static Transform CreateHead(Transform drone, string name, Vector3 position, float pitch)
    {
        var mount=new GameObject(name).transform;
        mount.SetParent(drone,false); mount.localPosition=position;
        mount.localRotation=Quaternion.Euler(0,180,0)*Quaternion.Euler(pitch,0,0);
        var housing=GameObject.CreatePrimitive(PrimitiveType.Cube);
        housing.name=name+"Housing"; housing.transform.SetParent(mount,false);
        housing.transform.localPosition=new Vector3(0,0,-.025f);
        housing.transform.localScale=new Vector3(.124f,.029f,.026f);
        return mount;
    }
    static RangeSource CaptureHead(RangeHead head, Transform drone, string folder)
    {
        string file=head.name+".bin";
        double stamp=Now();
        int rows=head.camera ? 48 : 90, columns=head.camera ? 64 : 80;
        float maximum=head.camera ? 6 : 15, minimum=head.camera ? .6f : .3f;
        float horizontalFov=head.camera ? 87 : 70, verticalFov=head.camera ? 56.5f : 77;
        using (var writer=new BinaryWriter(File.Create(Path.Combine(folder,file))))
        for (int row=0;row<rows;row++)
        for (int column=0;column<columns;column++)
        {
            float horizontal=(-horizontalFov/2+horizontalFov*column/(columns-1))*Mathf.Deg2Rad;
            float vertical=(-verticalFov/2+verticalFov*row/(rows-1))*Mathf.Deg2Rad;
            Vector3 direction=head.mount.TransformDirection(new Vector3(Mathf.Sin(horizontal)*Mathf.Cos(vertical),
                Mathf.Sin(vertical),Mathf.Cos(horizontal)*Mathf.Cos(vertical)));
            float range=maximum;
            byte state=head.camera ? (byte)0 : (byte)2;
            if (Physics.Raycast(head.mount.position,direction,out RaycastHit hit,maximum,
                    Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore))
            {
                range=hit.distance;
                state=range<minimum ? (byte)0 : hit.transform.IsChildOf(drone) ? (byte)3 : (byte)1;
            }
            Vector3 point=Ros(head.mount.position+direction*range);
            writer.Write(point.x); writer.Write(point.y); writer.Write(point.z); writer.Write(range); writer.Write(state);
        }
        return new RangeSource { name=head.name,file=file,kind=head.camera ? "ideal_finite_depth" : "ideal_lidar",
            origin=Ros(head.mount.position),stamp=stamp };
    }
    static FrontNavigationTrial() => EditorApplication.update += Tick;
    public static void Begin()
    {
        if (PhysicsFlightProfile.Selected) throw new InvalidOperationException("Front trial uses direct motion; select legacy flight first.");
        if (EditorApplication.isPlayingOrWillChangePlaymode) throw new InvalidOperationException("Stop Play first.");
        string output = Environment.GetEnvironmentVariable("FRONT_TRIAL_OUTPUT");
        if (string.IsNullOrEmpty(output) || Directory.Exists(output)) throw new InvalidOperationException("Use a new FRONT_TRIAL_OUTPUT.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        SessionState.SetBool(Running, true);
        EditorApplication.isPlaying = true;
    }
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.BeforeSceneLoad)]
    static void DisableNetwork()
    {
        if (SessionState.GetBool(Running, false)) ROSConnection.GetOrCreateInstance().ConnectOnStart = false;
    }
    static void Tick()
    {
        if (!SessionState.GetBool(Running, false) || !EditorApplication.isPlaying) return;
        try
        {
            if (routine == null) routine = Run();
            if (routine.MoveNext()) return;
            Finish(0);
        }
        catch (Exception error) { Debug.LogException(error); Finish(1); }
    }
    static void Finish(int status)
    {
        routine = null;
        SessionState.SetBool(Running, false);
        EditorApplication.isPlaying = false;
        if (Application.isBatchMode) EditorApplication.Exit(status);
    }
    static double Now() => (DateTime.UtcNow-new DateTime(1970,1,1)).TotalSeconds;
    static float ExecutionStep(ref double previous)
    {
        double now=Now();
        float elapsed=Mathf.Clamp((float)(now-previous),0,.05f);
        previous=now;
        return elapsed;
    }
    static Vector3 Ros(Vector3 value) => new Vector3(value.x,value.z,value.y);
    static bool Finite(Vector3 value) => float.IsFinite(value.x) && float.IsFinite(value.y) && float.IsFinite(value.z);
    static void AuditGeometry(Transform root)
    {
        // Independent of the planner: fail if its declared conservative envelope
        // cannot contain the actual rendered/collision geometry plus 25 cm.
        foreach (var component in root.GetComponentsInChildren<Renderer>())
        {
            if (!component.enabled) continue;
            CheckBounds(component.localBounds,component.transform,root.position);
        }
        foreach (var component in root.GetComponentsInChildren<Collider>())
        {
            if (!component.enabled || component.isTrigger) continue;
            if (component is BoxCollider box)
                CheckBounds(new Bounds(box.center,box.size),box.transform,root.position);
            else CheckBounds(component.bounds,null,root.position);
        }
        foreach (var rotor in root.GetComponentsInChildren<DeliveryRotor>())
        foreach (var renderer in rotor.GetComponentsInChildren<Renderer>())
        {
            float orbit=Vector3.Distance(rotor.transform.position,renderer.bounds.center)+renderer.bounds.extents.magnitude;
            Vector3 offset=rotor.transform.position-root.position;
            if (new Vector2(offset.x,offset.z).magnitude+orbit>.001f+1.85f)
                throw new InvalidOperationException("Rotor sweep exceeds declared envelope.");
        }
    }
    static void CheckBounds(Bounds bounds, Transform owner, Vector3 root)
    {
        for (int x=-1;x<=1;x+=2)
        for (int y=-1;y<=1;y+=2)
        for (int z=-1;z<=1;z+=2)
        {
            Vector3 corner=bounds.center+Vector3.Scale(bounds.extents,new Vector3(x,y,z));
            Vector3 p=(owner != null ? owner.TransformPoint(corner) : corner)-root;
            if (new Vector2(p.x,p.z).magnitude>1.851f || p.y> .851f || p.y< -1.261f)
                throw new InvalidOperationException("Body/load exceeds declared envelope: "+owner+" offset "+p);
        }
    }
    static void Solid(string name, Vector3 center, Vector3 size)
    {
        var item = GameObject.CreatePrimitive(PrimitiveType.Cube);
        item.name = name; item.transform.position = center; item.transform.localScale = size;
    }
    static IEnumerator Run()
    {
        yield return null;
        string output = Environment.GetEnvironmentVariable("FRONT_TRIAL_OUTPUT");
        Directory.CreateDirectory(output);
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var drone = course.drone;
        drone.GetComponent<DroneCameraPublisher>().enabled = false;
        drone.GetComponent<ForwardObstacleCamera>().enabled = false;
        drone.GetComponent<FixedLidar>().enabled = false;
        drone.GetComponent<DroneCommandSubscriber>().enabled = false;
        var scripted = drone.GetComponent<HardcodedWarehouseFlight>();
        if (scripted != null) scripted.enabled = false;
        bool loaded = Environment.GetEnvironmentVariable("FRONT_TRIAL_LOADED") == "1";
        if (loaded)
        {
            drone.transform.position = course.package.transform.position -
                (drone.packageMount.position-drone.transform.position)+Vector3.up*.15f;
            Physics.SyncTransforms();
            if (!drone.PickUpPackage()) throw new InvalidOperationException("Pickup failed.");
            double pickupDeadline = Now()+5;
            while (drone.IsBusy && Now()<pickupDeadline) yield return null;
            if (!drone.HasPackage) throw new InvalidOperationException("No attached package.");
        }
        bool warehouse = Environment.GetEnvironmentVariable("FRONT_TRIAL_WAREHOUSE") == "1";
        string scenario=Environment.GetEnvironmentVariable("FRONT_TRIAL_SCENARIO") ?? "barrier";
        string layout=Environment.GetEnvironmentVariable("FRONT_TRIAL_LAYOUT") ?? "nose";
        Vector3 start = warehouse ? new Vector3(34,3,50) : new Vector3(1000,3,1000);
        if (!warehouse)
        {
            Solid("TrialFloor",new Vector3(1000,-.25f,1012),new Vector3(16,.5f,36));
            Solid("TrialCeiling",new Vector3(1000,6.25f,1012),new Vector3(16,.5f,36));
            Solid("TrialLeftWall",new Vector3(991.75f,3,1012),new Vector3(.5f,6,36));
            Solid("TrialRightWall",new Vector3(1008.25f,3,1012),new Vector3(.5f,6,36));
            if (scenario=="thin") Solid("TrialThinPost",new Vector3(1000.8f,2,1010),new Vector3(.04f,4,.04f));
            else if (scenario=="overhang") Solid("TrialOverhang",new Vector3(1001,3.7f,1010),new Vector3(4,.5f,1));
            else if (scenario=="low") Solid("TrialLowObstacle",new Vector3(1001,1,1010),new Vector3(4,2,1));
            else if (scenario=="barrier") Solid("TrialBarrier",new Vector3(1001,2,1010),new Vector3(4,4,1));
            else throw new InvalidOperationException("Unknown scenario.");
            Solid("TrialEndWall",new Vector3(1000,3,1029),new Vector3(16,6,.5f));
        }
        drone.transform.SetPositionAndRotation(start,Quaternion.Euler(0,180,0));
        if (Array.IndexOf(new[] { "nose","high","low","pair","triple","camera" },layout)<0)
            throw new InvalidOperationException("Unknown sensor layout.");
        Vector3 mainPosition=layout=="high" ? new Vector3(0,.6f,-1.2f) :
            layout=="low" ? new Vector3(0,-.6f,-1.4f) : new Vector3(0,0,-1.4f);
        var mount=CreateHead(drone.transform,"front",mainPosition,0);
        var heads=new System.Collections.Generic.List<RangeHead> {
            new RangeHead { mount=mount,name="front",camera=layout=="camera" } };
        if (layout=="pair" || layout=="triple")
            heads.Add(new RangeHead { name="lower_depth",camera=true,
                mount=CreateHead(drone.transform,"lower_depth",new Vector3(0,-.6f,-1.4f),45) });
        if (layout=="triple")
            heads.Add(new RangeHead { name="upper_depth",camera=true,
                mount=CreateHead(drone.transform,"upper_depth",new Vector3(0,.6f,-1.2f),-60) });
        File.WriteAllText(Path.Combine(output,"configuration.txt"),
            "layout="+layout+" scenario="+scenario+" loaded="+loaded+" main_local="+mainPosition);
        // Explicit ideal front 3-D range sensor, not simulated stereo no-return evidence.
        // 70 x 77 degree FOV; 80 x 90 measured rays; Euclidean range 0.3–15 m.
        course.RefreshFlightColliders();
        Physics.SyncTransforms();
        bool surveyClear = true;
        foreach (var hit in Physics.OverlapBox(start+Vector3.forward,new Vector3(3,1.75f,4),Quaternion.identity,
                     Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore))
            if (!hit.transform.IsChildOf(drone.transform)) surveyClear = false;
        string run = Guid.NewGuid().ToString("N");
        File.WriteAllText(Path.Combine(output,"run.txt"),run);
        double duration=Environment.GetEnvironmentVariable("FRONT_TRIAL_WAREHOUSE")=="1" ? 600 : 240;
        double deadline = Now()+duration;
        float sensorPitch=0;
        for (int sequence = 0; sequence < 1500 && Now()<deadline; sequence++)
        {
            Physics.SyncTransforms();
            AuditGeometry(drone.transform);
            var stamp = DroneCameraMessages.UtcStamp();
            var geometry = drone.GetComponent<DroneCameraPublisher>().CaptureSelfGeometry(stamp);
            string folder = Path.Combine(output,sequence.ToString("D5"));
            Directory.CreateDirectory(folder);
            var sources=new RangeSource[heads.Count];
            for (int index=0;index<heads.Count;index++) sources[index]=CaptureHead(heads[index],drone.transform,folder);
            File.WriteAllText(Path.Combine(folder,"observation.json"),JsonUtility.ToJson(new Observation {
                sequence=sequence, run=run, stamp=stamp.sec+stamp.nanosec/1e9,
                root=Ros(drone.transform.position),forward=Ros(-drone.transform.forward),loaded=drone.HasPackage,
                contact=course.CollisionObserved,contact_name=course.ContactName,
                self_min=geometry.self_min,self_max=geometry.self_max,initial_survey_clear=surveyClear,
                pitch_degrees=sensorPitch,sources=sources
            }));
            File.WriteAllText(Path.Combine(folder,"ready"),"");
            string actionPath=Path.Combine(folder,"action.json");
            double waitDeadline=Math.Min(deadline,Now()+25);
            while (!File.Exists(actionPath) && Now()<waitDeadline) yield return null;
            if (!File.Exists(actionPath)) throw new TimeoutException("Python controller action timed out.");
            var action=JsonUtility.FromJson<Action>(File.ReadAllText(actionPath));
            if (action.run!=run || action.sequence!=sequence || !double.IsFinite(action.expires) ||
                action.expires<Now() || action.expires>Now()+.6)
                throw new InvalidOperationException("Stale or mismatched action.");
            if (action.mode=="finish") break;
            if (action.mode=="move")
            {
                double previous=Now();
                Vector3 target=Ros(action.target);
                if (!Finite(target) || Vector3.Distance(target,drone.transform.position)>.25001f ||
                    Vector3.Angle(target-drone.transform.position,-drone.transform.forward)>.1f)
                    throw new InvalidOperationException("Only short forward moves are allowed.");
                Vector3 anchor=drone.transform.position;
                float length=Vector3.Distance(anchor,target), travelled=0;
                while (Vector3.Distance(target,drone.transform.position)>.0001f && Now()<action.expires)
                {
                    travelled=Mathf.Min(length,travelled+.8f*ExecutionStep(ref previous));
                    // Interpolate from the fixed anchor: repeated float additions
                    // at large world coordinates otherwise accumulate lateral drift.
                    Vector3 next=Vector3.Lerp(anchor,target,travelled/length);
                    course.ObserveCommand(next);
                    if (course.CollisionObserved) throw new InvalidOperationException("Observer detected contact: "+course.ContactName);
                    drone.transform.position=next;
                    yield return null;
                }
            }
            else if (action.mode=="yaw")
            {
                double previous=Now();
                if (!float.IsFinite(action.yaw)) throw new InvalidOperationException("Invalid yaw.");
                Quaternion target=Quaternion.Euler(0,action.yaw,0);
                if (Quaternion.Angle(target,drone.transform.rotation)>15.01f)
                    throw new InvalidOperationException("Yaw increment too large.");
                while (Quaternion.Angle(target,drone.transform.rotation)>.01f && Now()<action.expires)
                {
                    drone.transform.rotation=Quaternion.RotateTowards(drone.transform.rotation,target,45*ExecutionStep(ref previous));
                    Physics.SyncTransforms();
                    yield return null;
                }
            }
            else if (action.mode=="pitch")
            {
                double previous=Now();
                if (!float.IsFinite(action.pitch) || Mathf.Abs(action.pitch)>60 ||
                    Mathf.Abs(action.pitch-sensorPitch)>30.01f)
                    throw new InvalidOperationException("Invalid head tilt.");
                while (Mathf.Abs(action.pitch-sensorPitch)>.01f && Now()<action.expires)
                {
                    sensorPitch=Mathf.MoveTowards(sensorPitch,action.pitch,120*ExecutionStep(ref previous));
                    mount.localRotation=Quaternion.Euler(0,180,0)*Quaternion.Euler(sensorPitch,0,0);
                    Physics.SyncTransforms();
                    yield return null;
                }
            }
            else if (action.mode!="hold") throw new InvalidOperationException("Unknown action mode.");
        }
        File.WriteAllText(Path.Combine(output,"executor-complete"),"Observer contact: "+course.CollisionObserved);
        Debug.Log("FRONT_NAVIGATION_EXECUTOR_FINISHED");
    }
}
