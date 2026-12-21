using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Seeded traffic independent of static route guidance and policy actions.
    /// Humans/forklifts translate without reacting to the agent. Static layouts
    /// remain owned by AvoidanceLayout; no route or future path enters sensing.</summary>
    public sealed class DynamicAvoidanceScenario
    {
        public readonly List<PilotObstacleMotion> Movers = new List<PilotObstacleMotion>();
        public string Kind { get; private set; }
        public int Seed { get; private set; }
        public int KindIndex { get; private set; }
        private readonly Transform arena;
        private static readonly string[] Kinds = { "crossing", "head_on", "overtaking", "blockage", "waypoint_turn", "mixed" };

        public DynamicAvoidanceScenario(Transform arena) { this.arena = arena; }

        public void Clear()
        {
            foreach (var mover in Movers) Object.DestroyImmediate(mover.gameObject);
            Movers.Clear();
        }

        public void Reset(int seed, Vector3 start, Vector3 goal, int encounter = -1)
        {
            Clear();
            Seed = seed;
            var random = new System.Random(seed);
            int kind = encounter < 0 ? (seed & int.MaxValue) % Kinds.Length : encounter;
            KindIndex = kind;
            Kind = Kinds[kind];
            Vector3 forward = goal - start;
            forward.y = 0f;
            forward.Normalize();
            Vector3 side = Vector3.Cross(Vector3.up, forward);
            Vector3 centre = Vector3.Lerp(start, goal, .35f + .3f * (float)random.NextDouble());
            int count = kind == 5 ? 3 : 1;
            for (int i = 0; i < count; i++)
            {
                int pattern = kind == 5 ? i : kind;
                bool forklift = random.Next(2) == 0;
                float height = forklift ? 3f + (float)random.NextDouble() : 1.6f + .4f * (float)random.NextDouble();
                Vector3 size = forklift ? new Vector3(1.2f, height, 2.4f) : new Vector3(.5f, height, .5f);
                // Ground-supported proxies; tall forklift loads intersect cruise
                // height. Humans can pass below the package at some heights.
                Vector3 at = centre;
                at.y = arena.position.y + height * .5f;
                Vector3[] path;
                if (pattern == 1) path = new[] { at + forward * 7f, at - forward * 7f };
                else if (pattern == 2) path = new[] { start - forward * 4f, goal + forward * 2f };
                else if (pattern == 4) path = new[] { at - side * 6f, at, at + forward * 6f, at + side * 6f };
                else path = new[] { at - side * (pattern == 3 ? 0f : 7f), at + side * 7f };
                for (int p = 0; p < path.Length; p++) path[p].y = at.y;
                GameObject proxy = GameObject.CreatePrimitive(PrimitiveType.Cube);
                proxy.name = forklift ? "ForkliftProxy" : "HumanProxy";
                proxy.transform.SetParent(arena, true);
                var mover = proxy.AddComponent<PilotObstacleMotion>();
                float speed = pattern == 2 ? 1.4f + (float)random.NextDouble() : .4f + 1.6f * (float)random.NextDouble();
                mover.ResetPath(path, size, speed, pattern == 3 ? 1f + 5f * (float)random.NextDouble() : .2f);
                Movers.Add(mover);
            }
            Physics.SyncTransforms();
        }

        public void Advance(float seconds)
        {
            foreach (var mover in Movers) mover.Advance(seconds);
            Physics.SyncTransforms();
        }

        public bool Contact(Vector3 from, Vector3 to)
        {
            if (LoadedTrainingContact.StaticSweep(from, to)) return true;
            foreach (var mover in Movers)
                if (LoadedTrainingContact.MovingSweep(from, to, mover)) return true;
            return false;
        }
    }
}
