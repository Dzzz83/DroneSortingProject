using System;
using System.IO;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Bounded physical-transform fixture; does not claim autonomous flight.</summary>
[InitializeOnLoad]
public static class CourseDashboardVerification
{
    const string Running = "CourseDashboardVerification.Running";
    static int frames;
    static double started, arrivalSince;
    static bool subscribed;
    static int arrivals;
    static NavigationStatus navigation;
    [Serializable] class NavigationStatus { public string state; public RunStatus run; }
    [Serializable] class RunStatus { public int reset_sequence; public double navigation_elapsed_wall_s; }
    static double frozenDuration;
    static CourseDashboardVerification() => EditorApplication.update += Tick;

    public static void Begin()
    {
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        CourseMapExporter.Export();
        SessionState.SetBool("TwoWarehouse.Verification",true);
        SessionState.SetBool(Running+".Navigation",false);
        SessionState.SetBool(Running,true);
        frames = 0;
        EditorApplication.isPlaying = true;
    }

    public static void BeginNavigation()
    {
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        SessionState.SetBool("TwoWarehouse.Verification",false);
        SessionState.SetBool(Running+".Navigation",true);
        SessionState.SetBool(Running,true);
        subscribed = false;
        arrivals = frames = 0;
        navigation = null;
        arrivalSince = 0;
        started = EditorApplication.timeSinceStartup;
        EditorApplication.isPlaying = true;
    }

    static void Require(bool condition, string reason)
    {
        if (!condition) throw new InvalidOperationException(reason);
    }

    static void Tick()
    {
        if (!SessionState.GetBool(Running,false) || !EditorApplication.isPlaying || ++frames < 5) return;
        if (SessionState.GetBool(Running+".Navigation",false)) { TickNavigation(); return; }
        int result = 0;
        try
        {
            var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            var publisher = course.GetComponent<DroneTelemetryPublisher>();
            Require(publisher != null,"Course telemetry is wired independently");
            Vector3 start = course.drone.transform.position;
            var first = publisher.Capture(1,1);
            Require(Vector3.Distance(first.position,new Vector3(start.x,start.z,start.y))<.00001f,"ROS coordinate conversion");
            Require(DroneTelemetryPublisher.LayoutRevisionValidated,"Exported layout matches physical scene");
            var camera = course.GetComponent<DroneCameraPublisher>();
            camera.enabled = false;
            course.drone.transform.position = start+new Vector3(.3f,.4f,0);
            var moved = publisher.Capture(1.5,1.5);
            Require(Math.Abs(Vector3.Distance(first.position,moved.position)-.5f)<.0001f,"Known physical 3D displacement");
            Require(moved.sample_sequence>first.sample_sequence && moved.unity_session_id==first.unity_session_id,"Independent ordered samples");
            Require(Math.Abs(Quaternion.Dot(moved.orientation,moved.orientation)-1)<.001f,"Normalized body orientation");
            course.ResetTrial();
            var reset = publisher.Capture(2,2);
            Require(reset.reset_sequence==first.reset_sequence+1 && reset.unity_session_id==first.unity_session_id,"Physical reset keeps session and advances trial");
            Require(Vector3.Distance(first.position,reset.position)<.0001f,"Reset restores physical start");
            Debug.Log("COURSE_DASHBOARD_VERIFICATION_PASS coordinate, displacement, camera independence, layout and reset");
        }
        catch (Exception error) { result=1; Debug.LogException(error); }
        SessionState.SetBool(Running,false);
        SessionState.SetBool("TwoWarehouse.Verification",false);
        EditorApplication.isPlaying = false;
        if (Application.isBatchMode) EditorApplication.Exit(result);
    }

    static void TickNavigation()
    {
        try
        {
            var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            if (!subscribed)
            {
                ROSConnection.GetOrCreateInstance().Subscribe<StringMsg>("/drone/navigation/status",
                    message => navigation = JsonUtility.FromJson<NavigationStatus>(message.data));
                subscribed = true;
                Application.runInBackground = true;
                QualitySettings.vSyncCount = 0;
                Application.targetFrameRate = 30;
                started = EditorApplication.timeSinceStartup;
            }
            Require(EditorApplication.timeSinceStartup-started<60,"Bounded navigation fixture timed out");
            Require(!course.CollisionObserved,"Navigation fixture reported a physical contact");
            if (navigation == null || navigation.run == null || navigation.run.reset_sequence!=course.ResetSequence) return;
            Require(navigation.state!="FAILED","Navigation producer reported failure");
            if (navigation.state!="ARRIVED") return;
            Require(Vector3.Distance(course.drone.transform.position,new Vector3(34,3,51))<.16f,"Physical nearby destination reached");
            if (arrivalSince==0)
            {
                arrivalSince=EditorApplication.timeSinceStartup;
                frozenDuration=navigation.run.navigation_elapsed_wall_s;
            }
            Require(Math.Abs(navigation.run.navigation_elapsed_wall_s-frozenDuration)<.0001,"Terminal duration remains frozen");
            if (EditorApplication.timeSinceStartup-arrivalSince<1) return;
            if (arrivals++==0)
            {
                Debug.Log("DASHBOARD_NAVIGATION_FIRST_ARRIVAL duration="+frozenDuration);
                course.ResetTrial();
                arrivalSince=0;
                return;
            }
            Debug.Log("COURSE_DASHBOARD_NAVIGATION_PASS two physical arrivals, reset and frozen timing");
            FinishNavigation(0);
        }
        catch (Exception error) { Debug.LogException(error); FinishNavigation(1); }
    }

    static void FinishNavigation(int result)
    {
        SessionState.SetBool(Running,false);
        EditorApplication.isPlaying=false;
        if (Application.isBatchMode) EditorApplication.Exit(result);
    }
}
