using System;
using System.Collections.Generic;
using System.IO;
using UnityEngine;
using Random = UnityEngine.Random;

namespace DroneSorting.PPO
{
    /// <summary>
    /// The TwoWarehouseDelivery map at flying height and its traffic, exported by CourseVoxelDump, for training
    /// arenas that fly the real course. Static, and drones have no colliders, so all these arenas share one copy.
    /// </summary>
    public sealed class MissionLayout
    {
        [Serializable]
        public class Mover
        {
            public Vector3 centre, half; // Unity axes, scene coordinates
            public float travelX, speed, turnRadius, reverseRange, recheckSeconds, exitDistance, doorRadius;
            public bool worker;
            public Vector2 lane, door; // the worker's flag and the doorway
            public CrossingPrediction prediction;
        }

        [Serializable]
        public class Map
        {
            public float bottom, top;
            public List<Rect> boxes = new List<Rect>(); // X and Z
            public List<Mover> movers = new List<Mover>();
        }

        public const float Height = 2.8f; // the mission's flying height; the boxes hold only for it
        public const float Size = 128f;
        public static readonly Vector3 Centre = new Vector3(35f, 0f, 110f); // of the arena, in scene coordinates
        private static readonly Rect Bounds = Rect.MinMaxRect(-9f, 47f, 79f, 173f); // just inside the export
        public static string FilePath => Path.GetFullPath(Path.Combine(Application.dataPath, "../../Training/results/course/arena.json"));

        public readonly Map map;
        private readonly Transform arena;

        public MissionLayout(Transform arena)
        {
            this.arena = arena;
            if (!File.Exists(FilePath)) throw new InvalidOperationException("Run CourseVoxelDump.Run first: no " + FilePath);
            map = JsonUtility.FromJson<Map>(File.ReadAllText(FilePath));
        }

        public Vector3 ToArena(Vector3 scene) => arena.TransformPoint(scene - Centre);
        public Vector2 ToArena(Vector2 scene)
        {
            Vector3 p = ToArena(new Vector3(scene.x, 0f, scene.y));
            return new Vector2(p.x, p.z);
        }

        public void Build()
        {
            foreach (Rect r in map.boxes) Wall(r);
            Wall(Rect.MinMaxRect(Bounds.xMin - 1f, Bounds.yMin - 1f, Bounds.xMax + 1f, Bounds.yMin));
            Wall(Rect.MinMaxRect(Bounds.xMin - 1f, Bounds.yMax, Bounds.xMax + 1f, Bounds.yMax + 1f));
            Wall(Rect.MinMaxRect(Bounds.xMin - 1f, Bounds.yMin, Bounds.xMin, Bounds.yMax));
            Wall(Rect.MinMaxRect(Bounds.xMax, Bounds.yMin, Bounds.xMax + 1f, Bounds.yMax));
            Physics.SyncTransforms();
        }

        private void Wall(Rect r)
        {
            var box = new GameObject("Mission box").AddComponent<BoxCollider>();
            box.transform.position = ToArena(new Vector3(r.center.x, (map.bottom + map.top) * 0.5f, r.center.y));
            // These edges and the rounded safety box both lie on cell edges, and PhysX may call touching faces an overlap.
            box.size = new Vector3(r.width - 0.02f, map.top - map.bottom - 0.02f, r.height - 0.02f);
        }

        /// <summary>Most trips start in Warehouse A; the rest in the yard, where recovering has to be learned, or just
        /// before the second truck's lane.</summary>
        public void Draw(out Vector3 start, out Vector3 goal)
        {
            float kind = Random.value;
            if (kind > 0.9f) start = Free(36f, 52f, 92f, 112f); // about to meet the second truck
            else start = kind < 0.25f ? ToArena(new Vector3(34f + Random.Range(-0.5f, 0.5f), Height, 50f + Random.Range(-0.5f, 0.5f)))
                : kind < 0.7f ? Free(26f, 42f, 52f, 64f) : Free(24f, 58f, 68f, 128f);
            goal = Random.value < 0.4f ? ToArena(new Vector3(34f, Height, 143.5f)) : Free(26f, 42f, 134f, 147f);
        }

        /// <summary>Just before the second truck sets off, on the way to the usual goal.</summary>
        public void DrawDrill(out Vector3 start, out Vector3 goal)
        {
            start = Free(38f, 50f, 102f, 113f);
            goal = Free(26f, 42f, 134f, 147f);
        }

        private Vector3 Free(float x0, float x1, float z0, float z1)
        {
            while (true)
            {
                Vector3 scene = new Vector3(Random.Range(x0, x1), Height, Random.Range(z0, z1)), p = ToArena(scene);
                bool clear = !SafetyBox.Blocked(p);
                foreach (Mover m in map.movers) // parked traffic is not a collider
                    clear &= Mathf.Abs(scene.x - m.centre.x) > m.half.x + 2.5f || Mathf.Abs(scene.z - m.centre.z) > m.half.z + 2.5f;
                if (clear) return p;
            }
        }
    }
}
