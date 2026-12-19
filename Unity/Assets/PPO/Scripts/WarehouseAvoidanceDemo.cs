using System.Collections.Generic;
using System.Linq;
using DroneDelivery;
using Unity.InferenceEngine;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using UnityEngine;
using UnityEngine.SceneManagement;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Flies the trained avoidance policy (ONNX, deterministic) through the existing
    /// TwoWarehouseDelivery scene, without ROS and without editing the scene.
    /// Turn it on with Tools > PPO > Fly PPO Policy On Play, then press Play.
    /// At startup it switches off the ROS mission (course, publishers, mission drone),
    /// spawns a copy of the drone driven by the policy, and flies the mission's route
    /// points at carry height: start, pickup, Warehouse A exit, yard, Warehouse B entrance,
    /// delivery, and back. After a crash or timeout the drone is placed at that leg's goal.
    /// The scene's own camera follows the policy drone.
    /// </summary>
    public class WarehouseAvoidanceDemo : MonoBehaviour, IAvoidanceCourse
    {
        public const string PrefKey = "DroneSorting.PPO.FlyDemo";
        public const string OnceKey = "DroneSorting.PPO.FlyDemoOnce"; // this editor session only
        private const string SceneName = "TwoWarehouseDelivery";

        // Scripts that talk to ROS or drive the mission drone; disabled in demo mode.
        private static readonly HashSet<string> RosScripts = new HashSet<string>
        {
            "WarehouseCourse", "DroneCommandSubscriber", "DroneStatePublisher", "DroneTelemetryPublisher",
            "DroneCameraPublisher", "PackageActionBridge", "LocalOccupancyPublisher", "DroneRgbCamera",
            "RenderedCaptureScheduler", "ROSConnection",
        };

        private static readonly string[] RoutePoints =
        {
            "DroneStart", "PickupPoint", "WarehouseAExit", "WarehouseBEntrance", "DeliveryPoint",
            "WarehouseBEntrance", "WarehouseAExit", "PickupPoint", "DroneStart",
        };

        // What ROS navigation asks: one destination, no intermediate exits.
        private static readonly string[] DirectRoutePoints = { "PickupPoint", "DeliveryPoint" };
        public const string DirectPrefKey = "DroneSorting.PPO.DirectRoute";

        public string modelResource = "DroneAvoidance_round6";
        public float flightHeight = 2.8f; // mission carry height
        public float speed = 0.5f; // inside the 0.3-0.6 m/s the ROS controller can fly
        public int maxStepsPerLeg = 20000; // 400 s: slow speeds on long legs
        public List<Vector3> route = new List<Vector3>();
        public List<string> routeNames = new List<string>();

        public Vector3 GoalPosition { get; private set; }

        private DroneAvoidanceAgent agent;
        private Transform droneTransform;
        private LineRenderer path;
        private readonly List<Vector3> pathPoints = new List<Vector3>();
        private int leg = -1;
        private bool resumeAtGoal;
        private int goals, timeouts, blocked;
        private string lastEvent = "";

        [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
        private static void Bootstrap()
        {
#if UNITY_EDITOR
            // The demo switches ROS off, so it must never join a recorded ROS run.
            if (UnityEditor.SessionState.GetBool("WarehouseVerification.Running", false)) return;
            if (!UnityEditor.EditorPrefs.GetBool(PrefKey, false) && !UnityEditor.SessionState.GetBool(OnceKey, false)) return;
            if (SceneManager.GetActiveScene().name != SceneName) return;
            new GameObject("PPO Avoidance Demo").AddComponent<WarehouseAvoidanceDemo>();
#endif
        }

        private void Awake()
        {
            Application.runInBackground = true;

            // Switch off ROS before any of its Start() methods run.
            foreach (var mb in FindObjectsByType<MonoBehaviour>(FindObjectsInactive.Include, FindObjectsSortMode.None))
            {
                if (RosScripts.Contains(mb.GetType().Name)) mb.enabled = false;
            }

            var missionDrone = FindFirstObjectByType<PackageHandling>(FindObjectsInactive.Include);
            GameObject missionRoot = missionDrone != null ? missionDrone.gameObject : null;
            if (missionRoot != null) missionRoot.SetActive(false);

            bool direct = false;
#if UNITY_EDITOR
            direct = UnityEditor.EditorPrefs.GetBool(DirectPrefKey, false);
#endif
            foreach (string name in direct ? DirectRoutePoints : RoutePoints)
            {
                GameObject point = GameObject.Find(name);
                if (point == null)
                {
                    Debug.LogError("PPO demo: route point not found: " + name);
                    continue;
                }
                Vector3 p = point.transform.position;
                route.Add(new Vector3(p.x, flightHeight, p.z));
                routeNames.Add(name);
            }

            BuildDrone(missionRoot);
            BuildMarkers();

            // The scene's camera rig follows whatever its drone field points at.
            var views = FindFirstObjectByType<WarehouseCourseViews>();
            if (views != null) views.drone = droneTransform;
            else Debug.LogWarning("PPO demo: WarehouseCourseViews not found; no follow camera.");

            droneTransform.gameObject.SetActive(true);
            Debug.Log($"PPO demo: flying {modelResource} over {route.Count - 1} legs at {flightHeight} m, {speed} m/s.");
        }

        private void BuildDrone(GameObject missionRoot)
        {
            var drone = new GameObject("PPO Drone");
            drone.SetActive(false);
            droneTransform = drone.transform;

            if (missionRoot != null)
            {
                // Copy of the (inactive) mission drone, reduced to visuals.
                GameObject visual = Instantiate(missionRoot, drone.transform, false);
                visual.name = "Visual";
                visual.transform.localPosition = Vector3.zero;
                visual.transform.localRotation = Quaternion.identity;
                StripToVisual(visual);
                visual.SetActive(true);
            }
            else
            {
                GameObject sphere = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                DestroyImmediate(sphere.GetComponent<Collider>());
                sphere.transform.SetParent(drone.transform, false);
                sphere.transform.localScale = Vector3.one * 0.7f;
            }

            var parameters = drone.AddComponent<BehaviorParameters>();
            parameters.BehaviorName = DroneAvoidanceAgent.BehaviorNameValue;
            parameters.BrainParameters.VectorObservationSize = DroneAvoidanceAgent.ObservationSize;
            parameters.BrainParameters.NumStackedVectorObservations = 1;
            parameters.BrainParameters.ActionSpec = Unity.MLAgents.Actuators.ActionSpec.MakeContinuous(1);
            parameters.Model = Resources.Load<ModelAsset>(modelResource);
            parameters.BehaviorType = BehaviorType.InferenceOnly;
            parameters.DeterministicInference = true;
            if (parameters.Model == null) Debug.LogError("PPO demo: model not found in Resources: " + modelResource);

            agent = drone.AddComponent<DroneAvoidanceAgent>();
            agent.course = this;
            agent.MaxStep = maxStepsPerLeg;
            agent.startHeadingNoise = 0f;
            agent.fixedSpeed = speed;

            var requester = drone.AddComponent<DecisionRequester>();
            requester.DecisionPeriod = 5;
            requester.TakeActionsBetweenDecisions = true;

            var pathObject = new GameObject("PPO Path");
            path = pathObject.AddComponent<LineRenderer>();
            path.useWorldSpace = true;
            path.widthMultiplier = 0.08f;
            path.material = new Material(Shader.Find("HDRP/Unlit"));
            path.material.SetColor("_UnlitColor", new Color(0.2f, 0.6f, 1f));
        }

        private static void StripToVisual(GameObject root)
        {
            // Cameras and sensor rigs are switched off; scripts, physics and colliders removed so
            // the sphere casts and collision test only ever see the scene.
            foreach (var cam in root.GetComponentsInChildren<Camera>(true)) cam.gameObject.SetActive(false);
            foreach (var mb in root.GetComponentsInChildren<MonoBehaviour>(true).Reverse())
            {
                if (!(mb is DeliveryRotor)) DestroyImmediate(mb);
            }
            foreach (var j in root.GetComponentsInChildren<Joint>(true)) DestroyImmediate(j);
            foreach (var c in root.GetComponentsInChildren<Collider>(true)) DestroyImmediate(c);
            foreach (var rb in root.GetComponentsInChildren<Rigidbody>(true)) DestroyImmediate(rb);
        }

        private void BuildMarkers()
        {
            for (int i = 0; i < route.Count; i++)
            {
                if (SafetyBox.Blocked(route[i]))
                {
                    Debug.LogWarning($"PPO demo: route point {routeNames[i]} at {route[i]} does not fit the safety box.");
                }
                var marker = GameObject.CreatePrimitive(PrimitiveType.Sphere);
                marker.name = "PPO Waypoint " + routeNames[i];
                DestroyImmediate(marker.GetComponent<Collider>());
                marker.transform.position = route[i];
                marker.transform.localScale = Vector3.one * 0.4f;
                SetColor(marker, new Color(0.2f, 0.85f, 0.3f));
            }
        }

        public float RemainingDistance(Vector3 p) => Vector3.Distance(p, GoalPosition);

        public void BeginEpisode(out Vector3 start, out Vector3 goal)
        {
            int legs = route.Count - 1;
            if (leg < 0)
            {
                leg = 0;
                start = route[0];
            }
            else if (resumeAtGoal)
            {
                start = route[leg + 1]; // skip past the failed leg
                leg = (leg + 1) % legs;
            }
            else
            {
                start = droneTransform.position;
                leg = (leg + 1) % legs;
            }
            resumeAtGoal = false;
            if (leg == 0) start = route[0]; // a new lap starts at the first point, not wherever it ended
            goal = route[leg + 1];
            GoalPosition = goal;
            if (pathPoints.Count > 0 && Vector3.Distance(pathPoints[pathPoints.Count - 1], start) > 0.5f)
            {
                pathPoints.Clear(); // the drone was placed, not flown: start a new path line
            }
        }

        public void RecordOutcome(AvoidanceOutcome outcome, int blockedSteps)
        {
            string legName = $"{routeNames[leg]} -> {routeNames[leg + 1]}";
            switch (outcome)
            {
                case AvoidanceOutcome.Goal:
                    goals++;
                    lastEvent = $"Reached {routeNames[leg + 1]}";
                    break;
                case AvoidanceOutcome.Timeout:
                    timeouts++;
                    resumeAtGoal = true;
                    lastEvent = $"Timed out on {legName}";
                    break;
            }
            blocked += blockedSteps;
            Debug.Log($"PPO demo: {lastEvent} at {droneTransform.position:F1}, "
                + $"held {blockedSteps * Time.fixedDeltaTime:F1} s by the safety box");
        }

        private void LateUpdate()
        {
            if (droneTransform == null || !droneTransform.gameObject.activeSelf) return;
            if (pathPoints.Count == 0 || Vector3.Distance(pathPoints[pathPoints.Count - 1], droneTransform.position) > 0.2f)
            {
                pathPoints.Add(droneTransform.position);
                path.positionCount = pathPoints.Count;
                path.SetPositions(pathPoints.ToArray());
            }
        }

        private void OnGUI()
        {
            if (agent == null || leg < 0) return;
            float[] d = agent.Travel;
            string Fmt(float v) => v >= SafetyBox.Range ? "clear" : v.ToString("F1") + " m";
            Vector3 toGoal = GoalPosition - droneTransform.position;
            toGoal.y = 0f;
            GUI.Box(new Rect(10, 130, 360, 175), GUIContent.none);
            GUI.Label(new Rect(20, 135, 350, 170),
                $"PPO avoidance demo ({modelResource}, deterministic, no ROS)\n" +
                $"Leg {leg + 1}/{route.Count - 1}: {routeNames[leg]} -> {routeNames[leg + 1]}  ({toGoal.magnitude:F1} m left)\n" +
                $"Speed {agent.Speed:F1} m/s   turn command {agent.LastTurn:+0.00;-0.00}\n" +
                $"Front {Fmt(d[0])}   Left {Fmt(d[12])}   Right {Fmt(d[4])}\n" +
                "(how far the loaded safety box can move)\n\n" +
                $"Waypoints reached {goals}   Timeouts {timeouts}   Held {blocked * Time.fixedDeltaTime:F1} s\n" +
                lastEvent);
        }

        private static void SetColor(GameObject go, Color color)
        {
            var r = go.GetComponent<Renderer>();
            var block = new MaterialPropertyBlock();
            r.GetPropertyBlock(block);
            block.SetColor("_BaseColor", color);
            r.SetPropertyBlock(block);
        }
    }
}
