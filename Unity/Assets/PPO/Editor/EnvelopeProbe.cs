using System.IO;
using DroneDelivery;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Prints the loaded drone's extents as the ROS safety check derives them: the enabled,
    /// non-trigger BoxColliders LocalOccupancyPublisher.Geometry() publishes, plus 0.25 m.
    /// Includes the rotor and fitting regions, which exist only after Play starts.
    /// Works on an unsaved copy of the open scene state; nothing is written to the scene.
    /// </summary>
    public static class EnvelopeProbe
    {
        public static void Run()
        {
            EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
            var handling = Object.FindAnyObjectByType<PackageHandling>();
            var text = "unloaded " + Extents(handling) + "\n";
            // WarehouseCourse adds these colliders when Play starts.
            VehicleGeometry.AddRotorRegions(handling.transform);
            VehicleGeometry.AddFittingRegions(handling.transform, handling);
            bool attached = Object.FindAnyObjectByType<DeliveryPackage>().Attach(handling, handling.packageMount);
            Physics.SyncTransforms();
            text += "attached " + attached + "\nloaded " + Extents(handling) + "\n";
            File.WriteAllText("Library/EnvelopeProbe.txt", text);
        }

        private static string Extents(PackageHandling handling)
        {
            Physics.SyncTransforms();
            Vector3 root = handling.transform.position, lo = Vector3.zero, hi = Vector3.zero;
            string parts = "";
            foreach (var c in handling.GetComponentsInChildren<BoxCollider>())
            {
                if (!c.enabled || c.isTrigger) continue;
                lo = Vector3.Min(lo, c.bounds.min - root);
                hi = Vector3.Max(hi, c.bounds.max - root);
                parts += $"\n  {c.name}: {c.bounds.min - root:F3} .. {c.bounds.max - root:F3}";
            }
            float halfX = Mathf.Max(-lo.x, hi.x) + .25f, halfZ = Mathf.Max(-lo.z, hi.z) + .25f;
            return $"half_x={halfX:F3} half_y(ros)={halfZ:F3} below={-lo.y + .25f:F3} above={hi.y + .25f:F3}{parts}";
        }
    }
}
