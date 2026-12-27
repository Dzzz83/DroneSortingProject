using System.Collections.Generic;
using Unity.MLAgents;
using Unity.MLAgents.Policies;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// One square training arena: floor, boundary walls, box obstacles, a goal marker and one
    /// TrafficAvoidanceAgent. Every episode draws a new layout (loading yard, doorways,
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
        public float maxBuildingWidth = 32f;
        public int maxEpisodeSteps = 15000; // 300 s at 50 Hz
        private const int ObstaclePool = 20;

        public int index;
        /// <summary>Flies the real course instead of drawn layouts; the first such arena builds it.</summary>
        public bool mission, buildsMission;
        /// <summary>Practises only the meeting with the course's second truck, in short episodes.</summary>
        public bool drill;
        private MissionLayout missionLayout;
        public int episodeIndex;

        public Vector3 GoalPosition => goalMarker.position;

        private readonly List<Transform> obstacles = new List<Transform>();
        private Transform goalMarker;
        private AvoidanceLayout layout;
        private AvoidanceRouteField routes;
        public bool Dynamic { get; private set; }
        public DynamicAvoidanceScenario Traffic { get; private set; }
        /// <summary>Moving obstacles for TrafficAvoidanceAgent; null in every other mode.</summary>
        public TrafficScenario Vehicles { get; private set; }
        public int EpisodeStage { get; private set; }
        public int EpisodeSeed { get; private set; }
        public string LayoutKind { get; set; }
        private int curriculumStage;

        public void Build(bool policyPilot = false)
        {
            Dynamic = policyPilot && System.Environment.GetEnvironmentVariable("PPO_DYNAMIC") == "1";
            curriculumStage = CurriculumScenario.ConfiguredStage;
            if (curriculumStage != 0 && !Dynamic)
                throw new System.InvalidOperationException("Curriculum requires shared dynamic Move/Wait training.");
            if (Dynamic)
            {
                flightHeightRange = new Vector2(2.8f, 2.8f);
                Traffic = new DynamicAvoidanceScenario(transform);
            }
            if (!policyPilot)
            {
                flightHeightRange = new Vector2(2.6f, 3f);
                maxEpisodeSteps = 12000; // 240 s
                // Warehouse B is 45 m wide with one door, so long searches must be practised.
                maxBuildingWidth = 46f;
                yardProbability = 0.2f;
                doorwayProbability = 0.1f;
                buildingProbability = 0.6f;
                Vehicles = new TrafficScenario();
            }
            if (mission)
            {
                missionLayout = new MissionLayout(transform);
                if (buildsMission) missionLayout.Build();
                goalMarker = new GameObject("Goal").transform;
                goalMarker.SetParent(transform, false);
                routes = new AvoidanceRouteField(transform, size, true);
                CreateAgent(false);
                return;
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
            if (policyPilot && DronePolicyPilotAgent.Contract == "shared_move_wait_v2" && !Dynamic)
                throw new System.InvalidOperationException("Recovery contract requires dynamic shared grid training");
            bool cnn = System.Environment.GetEnvironmentVariable("PPO_PILOT") == "cnn";
            if (policyPilot && DronePolicyPilotAgent.Contract == "shared_move_wait_v2"
                && (!cnn || System.Environment.GetEnvironmentVariable("PPO_SHARED_GRID") != "48"))
                throw new System.InvalidOperationException("Recovery contract requires a 5x48x48 CNN");
            parameters.BehaviorName = policyPilot ? "DronePolicyPilot"
                : TrafficAvoidanceAgent.BehaviorNameValue;
            parameters.BrainParameters.VectorObservationSize = policyPilot
                ? (cnn ? DronePolicyPilotAgent.ConfiguredVectorSize : DronePolicyPilotAgent.StackedSize)
                : TrafficAvoidanceAgent.ObservationSize;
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
                var agent = drone.AddComponent<TrafficAvoidanceAgent>();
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
            int selectedStage = AvoidanceTrainingManager.EvaluationStage;
            if (selectedStage == 0) selectedStage = curriculumStage;
            if (selectedStage != 0)
            {
                int seed = evalSeed != 0 ? evalSeed : 17;
                string configuredSeed = System.Environment.GetEnvironmentVariable("PPO_TRAINING_SEED");
                if (evalSeed == 0 && configuredSeed != null) seed = int.Parse(configuredSeed);
                EpisodeSeed = unchecked(seed * 1000003 + index * 10007 + episodeIndex);
                Random.InitState(EpisodeSeed);
                EpisodeStage = CurriculumScenario.Select(selectedStage, EpisodeSeed, evalSeed != 0);
            }
            if (evalSeed != 0) Random.InitState(unchecked(evalSeed * 1000003 + index * 10007 + episodeIndex));
            int trafficSeed = !Dynamic ? 0 : evalSeed != 0
                ? unchecked(evalSeed * 1000003 + index * 10007 + episodeIndex) : Random.Range(1, int.MaxValue);
            episodeIndex++;
            if (Dynamic) Traffic.Clear();

            if (mission)
            {
                do
                {
                    if (drill) missionLayout.DrawDrill(out start, out goal);
                    else missionLayout.Draw(out start, out goal);
                    routes.Rebuild(goal, MissionLayout.Height);
                } while (float.IsInfinity(routes.RouteLength(start)));
                goalMarker.position = goal;
                routes.ResetRemaining(start);
                Vehicles.ResetMission(missionLayout, start, GetComponentInChildren<TrafficAvoidanceAgent>().transform);
                return;
            }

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
            if (Vehicles != null)
            {
                routes.ResetRemaining(start);
                List<Vector3> route = routes.Route(start);
                Vector3 from = start, to = goal;
                Vehicles.Reset(start, goal, transform.position.y, f => route.Count == 0 ? Vector3.Lerp(from, to, f)
                    : route[Mathf.RoundToInt(f * (route.Count - 1))], routes.RouteLength);
            }
            if (Dynamic)
            {
                routes.ResetRemaining(start);
                if (EpisodeStage == 0 || EpisodeStage >= 4)
                {
                    int encounter = EpisodeStage == 4 ? (trafficSeed & int.MaxValue) % 5
                        : EpisodeStage == 5 ? 5 : -1;
                    Traffic.Reset(trafficSeed, start, goal, encounter);
                }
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
            if (mission && !drill)
            {
                stats.Add("Mission/GoalRate", goal ? 1f : 0f);
                stats.Add("Mission/ContactRate", outcome == AvoidanceOutcome.Contact ? 1f : 0f);
            }
            if (EpisodeStage != 0)
            {
                stats.Add("Curriculum/Stage", EpisodeStage);
                stats.Add("Curriculum/Movers", Traffic.Movers.Count);
                stats.Add("Curriculum/Layout", LayoutKind == "open" ? 0f : LayoutKind == "scattered" ? 1f
                    : LayoutKind == "yard" ? 2f : LayoutKind == "doorways" ? 3f : 4f);
                stats.Add("Curriculum/Encounter", Traffic.Movers.Count == 0 ? -1f : Traffic.KindIndex);
            }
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
