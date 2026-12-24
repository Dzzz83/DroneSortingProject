using System.IO;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Writes the whole TwoWarehouseDelivery course as 0.25 m occupancy cells, using the same
    /// cell test as LocalOccupancyPublisher. Training/ppo_avoidance/fly_course.py cuts ROS
    /// snapshots from it to run the real planner and controller without ROS or Unity.
    /// </summary>
    public static class CourseVoxelDump
    {
        private const float Resolution = .25f;
        // ROS cell indices: X -10..80 m, Y 30..145 m, Z -0.5..6.5 m.
        private static readonly int[] Origin = { -40, 120, -2 };
        private static readonly int[] Shape = { 360, 460, 28 };

        public static void Run()
        {
            EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
            var handling = Object.FindAnyObjectByType<PackageHandling>();
            Object.FindAnyObjectByType<DeliveryPackage>().Attach(handling, handling.packageMount);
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
                $"{{\"origin\":[{string.Join(",", Origin)}],\"shape\":[{string.Join(",", Shape)}],\"resolution\":0.25}}");
        }
    }
}
