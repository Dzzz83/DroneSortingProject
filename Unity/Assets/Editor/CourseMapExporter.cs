using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>Export display geometry from the existing course, without changing its objects.</summary>
public static class CourseMapExporter
{
    [Serializable] public class Shape
    {
        public string id, label, kind, approximation;
        public Vector2[] points;
        public float z_min, z_max;
    }
    [Serializable] public class Landmark { public string kind, label; public Vector3 position; }
    [Serializable] public class Region { public string label; public Vector2 center; }
    [Serializable] public class Map
    {
        public int schema_version = 1;
        public string frame_id = "warehouse", layout_id = "two_warehouse", revision, source_scene;
        public Shape[] shapes;
        public Landmark[] landmarks;
        public Region[] regions;
        public float[] bounds, fit_bounds;
    }

    static string Root => Directory.GetParent(Application.dataPath).Parent.FullName;
    static string MapPath => Path.Combine(Root, "ROS1/package/config/course_maps/two_warehouse.json");

    [MenuItem("Drone Delivery/Export Course Dashboard Map")]
    public static void Export()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Stop Play before exporting the saved course.");
        if (SceneManager.GetActiveScene().path != "Assets/Scenes/TwoWarehouseDelivery.unity")
            EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
        if (SceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save intended scene changes before exporting.");
        Map map = Build();
        string json = JsonUtility.ToJson(map) + "\n";
        Directory.CreateDirectory(Path.GetDirectoryName(MapPath));
        File.WriteAllText(MapPath, json);
        // Identical generated resource lets Unity identify the displayed layout.
        File.WriteAllText("Assets/Resources/CourseMap.json", json);
        AssetDatabase.Refresh();
        Debug.Log($"COURSE_MAP_EXPORTED shapes={map.shapes.Length} revision={map.revision}");
    }

    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void ValidateLiveLayout()
    {
        DroneTelemetryPublisher.LayoutRevisionValidated = false;
        if (SceneManager.GetActiveScene().path != "Assets/Scenes/TwoWarehouseDelivery.unity") return;
        try
        {
            Map actual = Build();
            var saved = Resources.Load<TextAsset>("CourseMap");
            DroneTelemetryPublisher.LayoutRevisionValidated = saved != null &&
                JsonUtility.FromJson<Map>(saved.text).revision == actual.revision;
            if (!DroneTelemetryPublisher.LayoutRevisionValidated)
                Debug.LogWarning("Dashboard layout differs from scene; export the course map again.");
        }
        catch (Exception error) { Debug.LogWarning("Dashboard layout validation: " + error.Message); }
    }

    public static Map Build()
    {
        var shapes = new List<Shape>();
        var regions = new List<Region>();
        foreach (string rootName in new[] { "Warehouse A", "Warehouse B", "Static loading yard" })
        {
            var root = GameObject.Find(rootName);
            if (root == null) throw new InvalidOperationException("Course map root missing: " + rootName);
            var colliders = root.GetComponentsInChildren<Collider>().Where(c => c.enabled && !c.isTrigger)
                .OrderBy(c => HierarchyPath(c.transform), StringComparer.Ordinal).ToArray();
            var projected = new Dictionary<string, Shape>();
            foreach (var collider in colliders)
            {
                Bounds b = collider.bounds;
                string name = collider.name;
                if (b.size.y < .15f || name.Contains("Floor") || name == "Yard asphalt") continue;
                string kind = b.min.y > 6 || name.IndexOf("lintel",StringComparison.OrdinalIgnoreCase) >= 0 ? "overhead" :
                    name.IndexOf("wall", StringComparison.OrdinalIgnoreCase) >= 0 ? "wall" : "obstacle";
                Vector2[] footprint;
                string approximation;
                if (collider is BoxCollider box)
                {
                    var corners = new List<Vector2>();
                    for (int x = -1; x <= 1; x += 2)
                    for (int y = -1; y <= 1; y += 2)
                    for (int z = -1; z <= 1; z += 2)
                    {
                        Vector3 p = box.transform.TransformPoint(box.center + Vector3.Scale(
                            box.size * .5f, new Vector3(x,y,z)));
                        corners.Add(new Vector2(p.x,p.z));
                    }
                    footprint = Hull(corners);
                    approximation = "box projection";
                }
                else if (collider is MeshCollider mesh && mesh.sharedMesh && mesh.sharedMesh.isReadable &&
                         mesh.transform.parent?.name == "Industrial equipment")
                {
                    // The dashboard draws one outer footprint per prop, including the reel flanges.
                    var projectedVertices = new List<Vector2>();
                    foreach (var vertex in mesh.sharedMesh.vertices)
                    {
                        var p = mesh.transform.TransformPoint(vertex);
                        projectedVertices.Add(new Vector2(p.x, p.z));
                    }
                    footprint = Hull(projectedVertices);
                    approximation = "mesh projection";
                }
                else
                {
                    footprint = new[] { new Vector2(b.min.x,b.min.z), new Vector2(b.max.x,b.min.z),
                        new Vector2(b.max.x,b.max.z), new Vector2(b.min.x,b.max.z) };
                    approximation = "conservative collider bounds";
                }
                string key = kind + string.Join(";", footprint.Select(p =>
                    p.x.ToString("F3", CultureInfo.InvariantCulture)+","+p.y.ToString("F3", CultureInfo.InvariantCulture)));
                if (projected.TryGetValue(key, out Shape existing))
                {
                    // Vertically stacked objects share one top-view footprint and height range.
                    existing.z_min = Mathf.Min(existing.z_min,b.min.y);
                    existing.z_max = Mathf.Max(existing.z_max,b.max.y);
                    continue;
                }
                var shape = new Shape { id = HierarchyPath(collider.transform), label = name,
                    kind = kind, points = footprint, z_min = b.min.y, z_max = b.max.y,
                    approximation = approximation };
                projected.Add(key,shape);
                shapes.Add(shape);
            }
            if (rootName != "Static loading yard" && colliders.Length > 0)
            {
                var bounds = colliders[0].bounds;
                foreach (var c in colliders) bounds.Encapsulate(c.bounds);
                regions.Add(new Region { label = rootName, center = new Vector2(bounds.center.x,bounds.center.z) });
            }
        }
        var landmarks = new List<Landmark>();
        foreach (var item in new[] { ("DroneStart", "start", "Start"), ("PickupPoint", "pickup", "Pickup A"),
                                     ("DeliveryPoint", "delivery", "Delivery B") })
        {
            var marker = GameObject.Find(item.Item1);
            if (marker == null) throw new InvalidOperationException("Missing course landmark: " + item.Item1);
            landmarks.Add(new Landmark { kind = item.Item2, label = item.Item3,
                position = DroneRosFrames.ToRosWorld(marker.transform.position) });
        }
        var points = shapes.SelectMany(s => s.points).ToArray();
        if (points.Length == 0) throw new InvalidOperationException("No course geometry exported.");
        Vector3 start = landmarks[0].position, destination = landmarks[2].position;
        var map = new Map { shapes = shapes.ToArray(), landmarks = landmarks.ToArray(), regions = regions.ToArray(),
            source_scene = "Assets/Scenes/TwoWarehouseDelivery.unity",
            bounds = new[] { points.Min(p=>p.x)-2, points.Min(p=>p.y)-2, points.Max(p=>p.x)+2, points.Max(p=>p.y)+2 },
            fit_bounds = new[] { Mathf.Min(start.x,destination.x)-26, Mathf.Min(start.y,destination.y)-12,
                                Mathf.Max(start.x,destination.x)+26, Mathf.Max(start.y,destination.y)+12 } };
        using (var hash = SHA256.Create())
            map.revision = BitConverter.ToString(hash.ComputeHash(Encoding.UTF8.GetBytes(JsonUtility.ToJson(map))))
                .Replace("-", "").ToLowerInvariant();
        return map;
    }

    static string HierarchyPath(Transform node) => node.parent == null ? node.name :
        HierarchyPath(node.parent) + "/" + node.name + "[" + node.GetSiblingIndex() + "]";

    static Vector2[] Hull(List<Vector2> input)
    {
        var points = input.Distinct().OrderBy(p=>p.x).ThenBy(p=>p.y).ToList();
        var hull = new List<Vector2>();
        foreach (var p in points)
        {
            while (hull.Count >= 2 && Cross(hull[hull.Count-1]-hull[hull.Count-2],p-hull[hull.Count-1]) <= 0)
                hull.RemoveAt(hull.Count-1);
            hull.Add(p);
        }
        int lower = hull.Count;
        for (int i = points.Count-2; i >= 0; i--)
        {
            var p = points[i];
            while (hull.Count > lower && Cross(hull[hull.Count-1]-hull[hull.Count-2],p-hull[hull.Count-1]) <= 0)
                hull.RemoveAt(hull.Count-1);
            hull.Add(p);
        }
        hull.RemoveAt(hull.Count-1);
        return hull.ToArray();
    }
    static float Cross(Vector2 a, Vector2 b) => a.x*b.y-a.y*b.x;
}
