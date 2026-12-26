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
            foreach (var f in Object.FindObjectsByType<DynamicForklift>(FindObjectsSortMode.None))
                Export(traffic, f.collisionBox, f.prediction, f.travel.x, f.forkliftSpeed, f.turnRadius, f.reverseRange,
                    f.collisionBox.bounds.extents.x, f.holdSeconds, f.stopAtEnd, "");
            foreach (var w in Object.FindObjectsByType<DoorCrossing>(FindObjectsSortMode.None))
            {
                Vector3 flag = w.flag.position;
                string lane = System.FormattableString.Invariant($"\"lane\":[{flag.x},{flag.z}],");
                foreach (var part in w.GetComponentsInChildren<Collider>())
                    if (part.enabled && !part.isTrigger)
                        Export(traffic, part, w.prediction, 2f * (w.entrance.position.x - w.transform.position.x),
                            w.walkingSpeed, 0f, 0f, 0f, 0f, true, lane);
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
            File.WriteAllBytes(Path.Combine(folder, "cells.bin"), cells);
            File.WriteAllText(Path.Combine(folder, "cells.json"),
                $"{{\"origin\":[{string.Join(",", Origin)}],\"shape\":[{string.Join(",", Shape)}],\"resolution\":0.25,\"traffic\":[{string.Join(",", traffic)}]}}");
        }

        /// <summary>Writes one moving box and takes it out of the static cells.</summary>
        private static void Export(List<string> traffic, Collider box, CrossingPrediction prediction, float travelX,
            float speed, float radius, float reverse, float halfWidth, float hold, bool stopAtEnd, string extra)
        {
            Vector3 lo = DroneRosFrames.ToRosWorld(box.bounds.min), hi = DroneRosFrames.ToRosWorld(box.bounds.max);
            string approach = string.Join(",", System.Array.ConvertAll(prediction.approach,
                p => System.FormattableString.Invariant($"[{p.x},{p.y}]")));
            traffic.Add(System.FormattableString.Invariant(
                $"{{\"name\":\"{box.name}\",{extra}\"lo\":[{lo.x},{lo.y},{lo.z}],\"hi\":[{hi.x},{hi.y},{hi.z}],\"travel\":[{travelX}],\"speed\":{speed},\"trigger_seconds\":{CrossingPrediction.LeadSeconds},\"approach\":[{approach}],\"half_width\":{halfWidth},\"reverse_range\":{reverse},\"turn_radius\":{radius},\"hold\":{hold},\"stop_at_end\":{(stopAtEnd ? "true" : "false")}}}"));
            box.enabled = false;
        }
    }
}
