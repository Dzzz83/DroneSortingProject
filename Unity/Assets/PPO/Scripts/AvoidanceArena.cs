using System.Collections.Generic;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// One square training arena: floor, boundary walls, box obstacles, a goal marker and one
    /// DroneAvoidanceAgent. Every episode draws a new layout (loading yard, doorways,
    /// a building with one door, or scattered boxes) and keeps it only if the drone's safety box has a route to the goal.
    /// </summary>
    public class AvoidanceArena : MonoBehaviour, IAvoidanceCourse
    {
        public float size = 48f;
        public float wallHeight = 10f;
        public Vector2 flightHeightRange = new Vector2(2.0f, 6.0f); // the mission carries at 2.8 m
        public float yardProbability = 0.25f;
        public float doorwayProbability = 0.2f;
        public float buildingProbability = 0.4f; // the rest are scattered boxes
        public int maxEpisodeSteps = 15000; // 300 s at 50 Hz
        private const int ObstaclePool = 20;

        public int index;
        public int episodeIndex;

        public Vector3 GoalPosition => goalMarker.position;

        private readonly List<Transform> obstacles = new List<Transform>();
        private Transform goalMarker;
        private AvoidanceLayout layout;
        private AvoidanceRouteField routes;
        public bool Dynamic { get; private set; }
        public DynamicAvoidanceScenario Traffic { get; private set; }

        public void Build(bool policyPilot = false)
        {
            Dynamic = policyPilot && System.Environment.GetEnvironmentVariable("PPO_DYNAMIC") == "1";
            if (Dynamic)
            {
                flightHeightRange = new Vector2(2.8f, 2.8f);
                Traffic = new DynamicAvoidanceScenario(transform);
            }
            float half = size * 0.5f;
            CreateBox("Floor", new Vector3(0f, -0.05f, 0f), new Vector3(size, 0.1f, size), new Color(0.35f, 0.35f, 0.38f));
            Color wall = new Color(0.55f, 0.5f, 0.45f);
            CreateBox("WallN", new Vector3(0f, wallHeight / 2f, half), new Vector3(size, wallHeight, 0.3f), wall);
            CreateBox("WallS", new Vector3(0f, wallHeight / 2f, -half), new Vector3(size, wallHeight, 0.3f), wall);
            CreateBox("WallE", new Vector3(half, wallHeight / 2f, 0f), new Vector3(0.3f, wallHeight, size), wall);
            CreateBox("WallW", new Vector3(-half, wallHeight / 2f, 0f), new Vector3(0.3f, wallHeight, size), wall);
            for (int i = 0; i < ObstaclePool; i++)
            {
                obstacles.Add(CreateBox("Obstacle" + i, Vector3.zero, Vector3.one, new Color(0.8f, 0.45f, 0.15f)));
            }

            GameObject goal = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            goal.name = "Goal";
            DestroyImmediate(goal.GetComponent<Collider>());
            goal.transform.SetParent(transform, false);
            goal.transform.localScale = Vector3.one * 0.6f;
            SetColor(goal, new Color(0.2f, 0.85f, 0.3f));
            goalMarker = goal.transform;

            layout = new AvoidanceLayout(this, obstacles);
            routes = new AvoidanceRouteField(transform, size);
            CreateAgent(policyPilot);
        }

        private void CreateAgent(bool policyPilot)
        {
            GameObject drone = GameObject.CreatePrimitive(PrimitiveType.Cube);
            drone.name = "DroneAgent";
            // No collider: the safety box is tested by query and must not see the drone itself.
            DestroyImmediate(drone.GetComponent<Collider>());
            drone.transform.SetParent(transform, false);
            drone.transform.localScale = new Vector3(0.8f, 0.4f, 1.2f);
            SetColor(drone, new Color(0.15f, 0.45f, 0.95f));
            drone.SetActive(false);

            var parameters = drone.AddComponent<BehaviorParameters>();
            bool cnn = System.Environment.GetEnvironmentVariable("PPO_PILOT") == "cnn";
            parameters.BehaviorName = policyPilot ? "DronePolicyPilot" : DroneAvoidanceAgent.BehaviorNameValue;
            parameters.BrainParameters.VectorObservationSize = policyPilot
                ? (cnn ? DronePolicyPilotAgent.VectorSize : DronePolicyPilotAgent.StackedSize)
                : DroneAvoidanceAgent.ObservationSize;
            parameters.BrainParameters.NumStackedVectorObservations = 1;
            parameters.BrainParameters.ActionSpec = policyPilot
                ? new Unity.MLAgents.Actuators.ActionSpec(1, new[] { 2 })
                : Unity.MLAgents.Actuators.ActionSpec.MakeContinuous(1);

            if (policyPilot)
            {
                if (cnn) drone.AddComponent<PilotGridSensorComponent>();
                var agent = drone.AddComponent<DronePolicyPilotAgent>();
                agent.course = this;
                agent.cnn = cnn;
                agent.dynamicArena = Dynamic ? this : null;
                agent.MaxStep = Dynamic ? 0 : 256;
            }
            else
            {
                var agent = drone.AddComponent<DroneAvoidanceAgent>();
                agent.course = this;
                agent.MaxStep = maxEpisodeSteps;
            }

            var requester = drone.AddComponent<DecisionRequester>();
            requester.DecisionPeriod = 5; // 50 Hz physics / 5 = 10 Hz, the ROS decision rate.
            requester.TakeActionsBetweenDecisions = true;
            drone.SetActive(true);
        }

        public void BeginEpisode(out Vector3 start, out Vector3 goal)
        {
            // In evaluation, this arena's k-th episode always draws the same layout.
            int evalSeed = AvoidanceTrainingManager.EvalSeed;
            if (evalSeed != 0) Random.InitState(unchecked(evalSeed * 1000003 + index * 10007 + episodeIndex));
            int trafficSeed = !Dynamic ? 0 : evalSeed != 0
                ? unchecked(evalSeed * 1000003 + index * 10007 + episodeIndex) : Random.Range(1, int.MaxValue);
            episodeIndex++;
            if (Dynamic) Traffic.Clear();

            for (int attempt = 0; ; attempt++)
            {
                layout.Generate(attempt, out start, out goal, out float height);
                Physics.SyncTransforms();

                start = transform.TransformPoint(start);
                goal = transform.TransformPoint(goal);
                if (SafetyBox.Blocked(start) || SafetyBox.Blocked(goal)) continue;
                routes.Rebuild(goal, height);
                if (!float.IsInfinity(routes.RouteLength(start))) break;
            }
            goalMarker.position = goal;
            if (Dynamic)
            {
                routes.ResetRemaining(start);
                Traffic.Reset(trafficSeed, start, goal);
            }
        }

        public float RemainingDistance(Vector3 position) => routes.RemainingDistance(position);

        public void RecordOutcome(AvoidanceOutcome outcome, int blockedSteps)
        {
            var stats = Academy.Instance.StatsRecorder;
            bool goal = outcome == AvoidanceOutcome.Goal;
            stats.Add("Avoidance/GoalRate", goal ? 1f : 0f);
            stats.Add("Avoidance/TimeoutRate", outcome == AvoidanceOutcome.Timeout ? 1f : 0f);
            stats.Add("Avoidance/ContactRate", outcome == AvoidanceOutcome.Contact ? 1f : 0f);
            stats.Add("Avoidance/CleanGoalRate", goal && blockedSteps == 0 ? 1f : 0f);
            stats.Add("Avoidance/BlockedSeconds", blockedSteps * Time.fixedDeltaTime);
        }

        private Transform CreateBox(string boxName, Vector3 localPosition, Vector3 scale, Color color)
        {
            GameObject box = GameObject.CreatePrimitive(PrimitiveType.Cube);
            box.name = boxName;
            box.transform.SetParent(transform, false);
            box.transform.localPosition = localPosition;
            box.transform.localScale = scale;
            SetColor(box, color);
            return box.transform;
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
