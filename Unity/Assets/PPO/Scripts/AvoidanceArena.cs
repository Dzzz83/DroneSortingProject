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
        private const float Node = 0.5f;

        public int index;
        public int episodeIndex;

        public Vector3 GoalPosition => goalMarker.position;

        private readonly List<Transform> obstacles = new List<Transform>();
        private Transform goalMarker;
        private int used;
        private float height;

        // Route length to the goal from each 0.5 m node, for the safety box; infinity = no route.
        private int nodes;
        private float[] routeLength;
        private bool[] nodeFree;
        private readonly Queue<int> queue = new Queue<int>();
        private float lastRoute = float.PositiveInfinity;

        public void Build()
        {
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

            nodes = Mathf.RoundToInt(size / Node) + 1;
            routeLength = new float[nodes * nodes];
            nodeFree = new bool[nodes * nodes];
            CreateAgent();
        }

        private void CreateAgent()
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
            parameters.BehaviorName = DroneAvoidanceAgent.BehaviorNameValue;
            parameters.BrainParameters.VectorObservationSize = DroneAvoidanceAgent.ObservationSize;
            parameters.BrainParameters.NumStackedVectorObservations = 1;
            parameters.BrainParameters.ActionSpec = Unity.MLAgents.Actuators.ActionSpec.MakeContinuous(1);

            var droneAgent = drone.AddComponent<DroneAvoidanceAgent>();
            droneAgent.course = this;
            droneAgent.MaxStep = maxEpisodeSteps;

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
            episodeIndex++;

            for (int attempt = 0; ; attempt++)
            {
                used = 0;
                height = Random.Range(flightHeightRange.x, flightHeightRange.y);
                float kind = Random.value;
                // After many failures fall back to an empty arena, which always has a route.
                if (attempt >= 30) Ends(Vector3.forward, 0f, out start, out goal);
                else if (kind < yardProbability) Yard(out start, out goal);
                else if (kind < yardProbability + doorwayProbability) Doorways(out start, out goal);
                else if (kind < yardProbability + doorwayProbability + buildingProbability) Buildings(out start, out goal);
                else Scattered(out start, out goal);
                for (int i = 0; i < obstacles.Count; i++) obstacles[i].gameObject.SetActive(i < used);
                Physics.SyncTransforms();

                start = transform.TransformPoint(start);
                goal = transform.TransformPoint(goal);
                if (SafetyBox.Blocked(start) || SafetyBox.Blocked(goal)) continue;
                BuildRoutes(goal);
                if (!float.IsInfinity(RouteLength(start))) break;
            }
            goalMarker.position = goal;
        }

        private void Ends(Vector3 dir, float lateral, out Vector3 start, out Vector3 goal)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            float reach = size * 0.5f - 3f;
            start = -dir * reach + side * Random.Range(-lateral, lateral) + Vector3.up * height;
            goal = dir * reach + side * Random.Range(-lateral, lateral) + Vector3.up * height;
        }

        private static Vector3 AxisDirection() => Quaternion.Euler(0f, 90f * Random.Range(0, 4), 0f) * Vector3.forward;

        /// <summary>Cargo groups lying across the route, like the TwoWarehouseDelivery yard.</summary>
        private void Yard(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = Random.value < 0.6f ? AxisDirection()
                : Quaternion.Euler(0f, Random.Range(0f, 360f), 0f) * Vector3.forward;
            Ends(dir, 5f, out start, out goal);
            CargoAcross(dir, start, goal, Random.Range(1, 7), 0.15f, 0.85f);
            int scattered = Random.Range(0, 4);
            for (int i = 0; i < scattered; i++) RandomBox();
        }

        private void CargoAcross(Vector3 dir, Vector3 start, Vector3 goal, int count, float from, float to)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            for (int i = 0; i < count; i++)
            {
                // Spread along the route so staggered groups leave a zigzag between them.
                float along = Mathf.Lerp(from, to, (i + Random.value) / count);
                Vector3 c = Vector3.Lerp(start, goal, along) + side * Random.Range(-6f, 6f);
                float yaw = Random.value < 0.7f ? 0f : Random.Range(-25f, 25f);
                Place(c, Random.Range(4f, 9f), Random.Range(2f, 5.5f),
                    Quaternion.LookRotation(dir) * Quaternion.Euler(0f, yaw, 0f));
            }
        }

        /// <summary>One or two walls across the route, each with one doorway, like the warehouse exits.</summary>
        private void Doorways(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = AxisDirection();
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Ends(dir, 16f, out start, out goal);
            int walls = Random.Range(1, 3);
            float half = size * 0.5f;
            for (int w = 0; w < walls; w++)
            {
                float along = walls == 1 ? Random.Range(-7f, 7f)
                    : w == 0 ? Random.Range(-14f, -6f) : Random.Range(6f, 14f);
                float gap = Random.Range(4.0f, 6.5f);
                float centre = Random.Range(-16f, 16f);
                float thick = Random.Range(0.25f, 2.5f);
                float left = centre - gap / 2f + half, right = half - (centre + gap / 2f);
                Quaternion turn = Quaternion.LookRotation(dir);
                Place(dir * along + side * (-half + left / 2f), left, thick, turn, true);
                Place(dir * along + side * (half - right / 2f), right, thick, turn, true);
            }
            if (Random.value < 0.6f) CargoAcross(dir, start, goal, Random.Range(1, 3), 0.35f, 0.65f);
        }

        /// <summary>
        /// The goal inside a building with one door, like Warehouse B; sometimes the start is in
        /// another. The door is rarely in line with the goal, so following the outer wall the
        /// wrong way is possible and costly.
        /// </summary>
        private void Buildings(out Vector3 start, out Vector3 goal)
        {
            Vector3 dir = AxisDirection();
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Ends(dir, 12f, out start, out goal);
            float width = Random.Range(12f, 32f), depth = Random.Range(8f, 14f);
            float lateral = Random.Range(-1f, 1f) * (size * 0.5f - width / 2f);
            Vector3 centre = dir * (size * 0.5f - depth / 2f - Random.Range(0f, 8f)) + side * lateral;
            goal = centre + side * Random.Range(-0.5f, 0.5f) * (width - 5f) + dir * Random.Range(-0.5f, 0.5f) * (depth - 5f)
                + Vector3.up * height;
            // Mostly the door faces the start; otherwise it is on a side wall.
            Building(centre, dir, width, depth, Random.value < 0.8f ? 0 : Random.value < 0.5f ? 1 : 2);
            if (Random.value < 0.35f)
            {
                float w = Random.Range(12f, 24f), d = Random.Range(8f, 11f);
                Vector3 c = -dir * (size * 0.5f - d / 2f) + side * Random.Range(-1f, 1f) * (size * 0.5f - w / 2f);
                start = c + side * Random.Range(-0.5f, 0.5f) * (w - 5f) + Vector3.up * height;
                Building(c, -dir, w, d, 0);
            }
            int cargo = Random.Range(0, 4), scattered = Random.Range(0, 4);
            if (cargo > 0) CargoAcross(dir, start, goal, cargo, 0.25f, 0.6f);
            for (int i = 0; i < scattered; i++) RandomBox();
        }

        /// <param name="dir">From the front wall into the building.</param>
        /// <param name="doorWall">0 front, 1 left side, 2 right side.</param>
        private void Building(Vector3 centre, Vector3 dir, float width, float depth, int doorWall)
        {
            Vector3 side = Vector3.Cross(Vector3.up, dir);
            Wall(centre - dir * depth / 2f, side, width, doorWall == 0);
            Wall(centre + dir * depth / 2f, side, width, false);
            Wall(centre - side * width / 2f, dir, depth, doorWall == 1);
            Wall(centre + side * width / 2f, dir, depth, doorWall == 2);
        }

        private void Wall(Vector3 middle, Vector3 along, float length, bool door)
        {
            Quaternion turn = Quaternion.LookRotation(Vector3.Cross(along, Vector3.up));
            const float thick = 0.4f;
            if (!door)
            {
                Place(middle, length, thick, turn, true);
                return;
            }
            float gap = Random.Range(4f, 6f);
            float left = Random.Range(0.3f, length - gap - 0.3f), right = length - gap - left;
            Place(middle + along * (left - length) / 2f, left, thick, turn, true);
            Place(middle + along * (length - right) / 2f, right, thick, turn, true);
        }

        private void Scattered(out Vector3 start, out Vector3 goal)
        {
            float half = size * 0.5f - 3f;
            start = new Vector3(Random.Range(-half, half), height, Random.Range(-half, half));
            do goal = new Vector3(Random.Range(-half, half), height, Random.Range(-half, half));
            while (Vector3.Distance(start, goal) < 8f);
            int count = Random.Range(6, 19);
            for (int i = 0; i < count; i++) RandomBox();
        }

        private void RandomBox()
        {
            float half = size * 0.5f - 1f;
            Place(new Vector3(Random.Range(-half, half), 0f, Random.Range(-half, half)), Random.Range(0.4f, 3.5f),
                Random.Range(0.4f, 3.5f), Quaternion.Euler(0f, Random.value < 0.5f ? 0f : Random.Range(0f, 90f), 0f));
        }

        /// <summary>Adds an obstacle `across` wide and `deep` along the rotation's forward.</summary>
        private void Place(Vector3 at, float across, float deep, Quaternion rotation, bool full = false)
        {
            if (used >= obstacles.Count) return;
            float bottom = 0f, top = wallHeight, kind = Random.value;
            if (!full && kind < 0.35f) top = height + Random.Range(-1.3f, 0.6f); // blocks part of the box
            else if (!full && kind < 0.45f) top = Mathf.Max(0.1f, height - Random.Range(1.8f, 3f)); // passes underneath
            else if (!full && kind < 0.55f) bottom = height + Random.Range(0.8f, 2f); // hangs overhead
            Transform o = obstacles[used++];
            o.localScale = new Vector3(across, top - bottom, deep);
            o.localPosition = new Vector3(at.x, (top + bottom) / 2f, at.z);
            o.localRotation = rotation;
        }

        private Vector3 NodePosition(int i) => transform.TransformPoint(
            new Vector3(i % nodes * Node - size * 0.5f, height, i / nodes * Node - size * 0.5f));

        private void BuildRoutes(Vector3 goal)
        {
            for (int i = 0; i < routeLength.Length; i++)
            {
                routeLength[i] = float.PositiveInfinity;
                nodeFree[i] = !SafetyBox.Blocked(NodePosition(i));
            }
            queue.Clear();
            ForNearNodes(goal, 2, i =>
            {
                routeLength[i] = Vector3.Distance(NodePosition(i), goal);
                queue.Enqueue(i);
            });
            while (queue.Count > 0)
            {
                int i = queue.Dequeue(), x = i % nodes, z = i / nodes;
                for (int dz = -1; dz <= 1; dz++)
                for (int dx = -1; dx <= 1; dx++)
                {
                    int nx = x + dx, nz = z + dz, n = nz * nodes + nx;
                    if ((dx == 0 && dz == 0) || nx < 0 || nz < 0 || nx >= nodes || nz >= nodes || !nodeFree[n]) continue;
                    bool diagonal = dx != 0 && dz != 0;
                    if (diagonal && (!nodeFree[z * nodes + nx] || !nodeFree[nz * nodes + x])) continue;
                    float length = routeLength[i] + (diagonal ? 1.41421356f : 1f) * Node;
                    if (length >= routeLength[n] - 1e-4f) continue;
                    routeLength[n] = length;
                    queue.Enqueue(n);
                }
            }
        }

        private void ForNearNodes(Vector3 world, int radius, System.Action<int> visit)
        {
            Vector3 p = transform.InverseTransformPoint(world);
            int cx = Mathf.RoundToInt((p.x + size * 0.5f) / Node), cz = Mathf.RoundToInt((p.z + size * 0.5f) / Node);
            for (int z = Mathf.Max(0, cz - radius); z <= Mathf.Min(nodes - 1, cz + radius); z++)
            for (int x = Mathf.Max(0, cx - radius); x <= Mathf.Min(nodes - 1, cx + radius); x++)
                if (nodeFree[z * nodes + x]) visit(z * nodes + x);
        }

        private float RouteLength(Vector3 world)
        {
            float best = float.PositiveInfinity;
            ForNearNodes(world, 1, i => best = Mathf.Min(best, routeLength[i] + Vector3.Distance(NodePosition(i), world)));
            return best;
        }

        public float RemainingDistance(Vector3 position)
        {
            float length = RouteLength(position);
            if (!float.IsInfinity(length)) lastRoute = length; // no free node near a tight spot: keep the last value
            return lastRoute;
        }

        public void RecordOutcome(AvoidanceOutcome outcome, int blockedSteps)
        {
            var stats = Academy.Instance.StatsRecorder;
            bool goal = outcome == AvoidanceOutcome.Goal;
            stats.Add("Avoidance/GoalRate", goal ? 1f : 0f);
            stats.Add("Avoidance/TimeoutRate", goal ? 0f : 1f);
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
