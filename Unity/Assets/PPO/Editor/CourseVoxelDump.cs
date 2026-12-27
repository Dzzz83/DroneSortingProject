using System.Collections.Generic;
using System.IO;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Writes the static TwoWarehouseDelivery course and its traffic's starting boxes as 0.25 m occupancy cells, using the same
    /// cell test as LocalOccupancyPublisher. Training/ppo_avoidance/fly_course.py cuts ROS
    /// snapshots from it to run the real planner and controller without ROS or Unity.
    /// </summary>
    public static class CourseVoxelDump
    {
        private const float Resolution = .25f;
        // ROS cell indices: X -10..80 m, Y 30..175 m, Z -0.5..6.5 m.
        private static readonly int[] Origin = { -40, 120, -2 };
        private static readonly int[] Shape = { 360, 580, 28 };

        public static void Run()
        {
            EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
            var handling = Object.FindAnyObjectByType<PackageHandling>();
            Object.FindAnyObjectByType<DeliveryPackage>().Attach(handling, handling.packageMount);
            // Traffic moves, so the simulation places it itself.
            var traffic = new List<string>();
            var arena = new MissionLayout.Map();
            foreach (var f in Object.FindObjectsByType<DynamicForklift>(FindObjectsSortMode.None))
            {
                arena.movers.Add(new MissionLayout.Mover { centre = f.collisionBox.bounds.center, half = f.collisionBox.bounds.extents,
                    travelX = f.travel.x, speed = f.forkliftSpeed, turnRadius = f.turnRadius, reverseRange = f.reverseRange,
                    recheckSeconds = f.recheckSeconds, prediction = f.prediction });
                Export(traffic, f.collisionBox, f.prediction, f.travel.x, f.forkliftSpeed, f.turnRadius, f.reverseRange,
                    f.collisionBox.bounds.extents.x, f.holdSeconds, f.stopAtEnd,
                    System.FormattableString.Invariant($"\"recheck_seconds\":{f.recheckSeconds},"));
            }
            foreach (var w in Object.FindObjectsByType<DoorCrossing>(FindObjectsSortMode.None))
            {
                Vector3 flag = w.flag.position;
                string lane = System.FormattableString.Invariant($"\"lane\":[{flag.x},{flag.z}],\"door\":[{w.entrance.position.x},{w.entrance.position.z}],\"door_radius\":{w.fallbackRadius},\"exit_distance\":{w.exitDistance},");
                foreach (var part in w.GetComponentsInChildren<Collider>())
                    if (part.enabled && !part.isTrigger)
                    {
                        arena.movers.Add(new MissionLayout.Mover { centre = part.bounds.center, half = part.bounds.extents,
                            travelX = 2f * (w.entrance.position.x - w.transform.position.x), speed = w.walkingSpeed,
                            worker = true, exitDistance = w.exitDistance, doorRadius = w.fallbackRadius,
                            lane = new Vector2(flag.x, flag.z), prediction = w.prediction,
                            door = new Vector2(w.entrance.position.x, w.entrance.position.z) });
                        Export(traffic, part, w.prediction, 2f * (w.entrance.position.x - w.transform.position.x),
                            w.walkingSpeed, 0f, 0f, 0f, 0f, true, lane);
                    }
            }
            Physics.SyncTransforms();
            var hits = new Collider[64];
            var cells = new byte[Shape[0] * Shape[1] * Shape[2]];
            int n = 0;
            for (int x = 0; x < Shape[0]; x++)
            for (int y = 0; y < Shape[1]; y++)
            for (int z = 0; z < Shape[2]; z++)
            {
                Vector3 center = DroneRosFrames.FromRos(new Vector3(Origin[0] + x + .5f, Origin[1] + y + .5f,
                    Origin[2] + z + .5f) * Resolution);
                int count = Physics.OverlapBoxNonAlloc(center, Vector3.one * (Resolution * .5f), hits,
                    Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore);
                bool occupied = count == hits.Length;
                for (int i = 0; i < count && !occupied; i++)
                    occupied = !hits[i].transform.IsChildOf(handling.transform);
                cells[n++] = occupied ? (byte)2 : (byte)1;
            }
            string folder = Path.GetFullPath(Path.Combine(Application.dataPath, "../../Training/results/course"));
            Directory.CreateDirectory(folder);
            string file = Path.Combine(folder, "cells.bin"); // left alone when unchanged: flights may be reading it
            if (!File.Exists(file) || !System.Linq.Enumerable.SequenceEqual(File.ReadAllBytes(file), cells)) File.WriteAllBytes(file, cells);
            Merge(cells, arena);
            File.WriteAllText(MissionLayout.FilePath, JsonUtility.ToJson(arena));
            file = Path.Combine(folder, "cells.json");
            string text = $"{{\"origin\":[{string.Join(",", Origin)}],\"shape\":[{string.Join(",", Shape)}],\"resolution\":0.25,\"traffic\":[{string.Join(",", traffic)}]}}";
            if (!File.Exists(file) || File.ReadAllText(file) != text) File.WriteAllText(file, text);
        }

        /// <summary>The cells the loaded drone can touch at the mission's height, merged into rectangles.</summary>
        private static void Merge(byte[] cells, MissionLayout.Map arena)
        {
            int low = Mathf.FloorToInt((MissionLayout.Height - SafetyBox.Below) / Resolution);
            int high = Mathf.CeilToInt((MissionLayout.Height + SafetyBox.Above) / Resolution);
            arena.bottom = low * Resolution;
            arena.top = high * Resolution;
            var solid = new bool[Shape[0], Shape[1]];
            for (int x = 0; x < Shape[0]; x++)
            for (int y = 0; y < Shape[1]; y++)
            for (int z = low; z < high; z++)
                solid[x, y] |= cells[(x * Shape[1] + y) * Shape[2] + z - Origin[2]] == 2;
            for (int x = 0; x < Shape[0]; x++)
            for (int y = 0; y < Shape[1]; y++)
            {
                if (!solid[x, y]) continue;
                int endY = y, endX = x;
                while (endY < Shape[1] && solid[x, endY]) endY++;
                bool full = true;
                while (full && ++endX < Shape[0])
                    for (int k = y; k < endY && full; k++) full = solid[endX, k];
                for (int i = x; i < endX; i++)
                for (int k = y; k < endY; k++) solid[i, k] = false;
                arena.boxes.Add(Rect.MinMaxRect((Origin[0] + x) * Resolution, (Origin[1] + y) * Resolution,
                    (Origin[0] + endX) * Resolution, (Origin[1] + endY) * Resolution));
            }
        }

        /// <summary>Writes one moving box and takes it out of the static cells.</summary>
        private static void Export(List<string> traffic, Collider box, CrossingPrediction prediction, float travelX,
            float speed, float radius, float reverse, float halfWidth, float hold, bool stopAtEnd, string extra)
        {
            Vector3 lo = DroneRosFrames.ToRosWorld(box.bounds.min), hi = DroneRosFrames.ToRosWorld(box.bounds.max);
            string approach = string.Join(",", System.Array.ConvertAll(prediction.approach,
                p => System.FormattableString.Invariant($"[{p.x},{p.y}]")));
            traffic.Add(System.FormattableString.Invariant(
                $"{{\"name\":\"{box.name}\",{extra}\"lo\":[{lo.x},{lo.y},{lo.z}],\"hi\":[{hi.x},{hi.y},{hi.z}],\"travel\":[{travelX}],\"speed\":{speed},\"trigger_seconds\":{prediction.leadSeconds},\"advance_seconds\":{prediction.advanceSeconds},\"initial_speed\":{prediction.initialSpeed},\"fallback_radius\":{prediction.fallbackRadius},\"fallback_seconds\":{prediction.fallbackSeconds},\"approach\":[{approach}],\"half_width\":{halfWidth},\"reverse_range\":{reverse},\"turn_radius\":{radius},\"hold\":{hold},\"stop_at_end\":{(stopAtEnd ? "true" : "false")}}}"));
            box.enabled = false;
        }
    }
}
