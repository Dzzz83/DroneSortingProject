using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEngine;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Writes the open scene's collider layout (per top-level object: count and world bounds)
    /// to Library/ColliderSurvey.txt, to choose flight heights and routes for the PPO demo.
    /// </summary>
    public static class ColliderSurvey
    {
        [MenuItem("Tools/PPO/Survey Colliders")]
        public static void Run()
        {
            var sb = new StringBuilder();
            var colliders = Object.FindObjectsByType<Collider>(FindObjectsInactive.Exclude, FindObjectsSortMode.None)
                .Where(c => c.enabled && !c.isTrigger).ToArray();
            foreach (var group in colliders.GroupBy(c => c.transform.root.name).OrderBy(g => g.Key))
            {
                Bounds b = group.First().bounds;
                foreach (var c in group) b.Encapsulate(c.bounds);
                sb.AppendLine($"{group.Key}: {group.Count()} colliders, min {b.min:F1} max {b.max:F1}");
            }

            sb.AppendLine();
            sb.AppendLine("Yard colliders (55 < z < 120, any root):");
            foreach (var c in colliders.Where(c => c.transform.root.name == "Static loading yard")
                         .OrderBy(c => c.bounds.center.z))
            {
                sb.AppendLine($"  {c.name} {c.GetType().Name} min {c.bounds.min:F1} max {c.bounds.max:F1}");
            }

            foreach (var name in new[] { "Drone", "Zones", "IntegrationPoints" })
            {
                var go = GameObject.Find(name);
                if (go == null) continue;
                sb.AppendLine($"{name} at {go.transform.position:F1}");
                foreach (Transform t in go.transform) sb.AppendLine($"  {t.name} at {t.position:F1}");
            }

            string path = Path.Combine(Application.dataPath, "..", "Library", "ColliderSurvey.txt");
            File.WriteAllText(path, sb.ToString());
            Debug.Log("Collider survey written to " + Path.GetFullPath(path));
        }
    }
}
