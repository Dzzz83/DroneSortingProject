using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Static navigable distance for layout acceptance and training rewards only.
    /// No route field is supplied to policy observations or live navigation.</summary>
    internal sealed class AvoidanceRouteField
    {
        private const float Node = 0.5f;
        private readonly Transform transform;
        private readonly float size;
        private readonly int nodes;
        private readonly float[] routeLength;
        private readonly bool[] nodeFree;
        private readonly Queue<int> queue = new Queue<int>();
        private float height;
        // Preserve the last finite value across queries and episodes.
        private float lastRoute = float.PositiveInfinity;

        private readonly bool fixedLayout; // free nodes are found once
        private bool measured;

        public AvoidanceRouteField(Transform transform, float size, bool fixedLayout = false)
        {
            this.fixedLayout = fixedLayout;
            this.transform = transform;
            this.size = size;
            nodes = Mathf.RoundToInt(size / Node) + 1;
            routeLength = new float[nodes * nodes];
            nodeFree = new bool[nodes * nodes];
        }

        private Vector3 NodePosition(int i) => transform.TransformPoint(
            new Vector3(i % nodes * Node - size * 0.5f, height, i / nodes * Node - size * 0.5f));

        public void Rebuild(Vector3 goal, float flightHeight)
        {
            height = flightHeight;
            BuildRoutes(goal);
        }

        private void BuildRoutes(Vector3 goal)
        {
            for (int i = 0; i < routeLength.Length; i++)
            {
                routeLength[i] = float.PositiveInfinity;
                if (!measured) nodeFree[i] = !SafetyBox.Blocked(NodePosition(i));
            }
            measured = fixedLayout;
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

        public float RouteLength(Vector3 world)
        {
            float best = float.PositiveInfinity;
            ForNearNodes(world, 1, i => best = Mathf.Min(best, routeLength[i] + Vector3.Distance(NodePosition(i), world)));
            return best;
        }

        /// <summary>The shortest route from a point, as node positions; empty when there is none.</summary>
        public List<Vector3> Route(Vector3 from)
        {
            var route = new List<Vector3>();
            int at = -1;
            float best = float.PositiveInfinity;
            ForNearNodes(from, 1, i => { if (routeLength[i] < best) { best = routeLength[i]; at = i; } });
            while (at >= 0)
            {
                route.Add(NodePosition(at));
                int next = -1;
                best = routeLength[at];
                ForNearNodes(NodePosition(at), 1, i => { if (routeLength[i] < best - 1e-4f) { best = routeLength[i]; next = i; } });
                at = next;
            }
            return route;
        }

        public void ResetRemaining(Vector3 start) => lastRoute = RouteLength(start);

        public float RemainingDistance(Vector3 position)
        {
            float length = RouteLength(position);
            if (!float.IsInfinity(length)) lastRoute = length; // no free node near a tight spot: keep the last value
            return lastRoute;
        }

    }
}
