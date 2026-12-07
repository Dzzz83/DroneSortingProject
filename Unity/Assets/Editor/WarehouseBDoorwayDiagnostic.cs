using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;

// Read-only Editor diagnostic. Does not save or modify scene objects or assets.
public static class WarehouseBDoorwayDiagnostic
{
    const float Cell = 0.20f;
    const string ScenePath = "Assets/Scenes/TwoWarehouseDelivery.unity";
    static string PathOf(Transform t) => t.parent ? PathOf(t.parent) + "/" + t.name : t.name;

    sealed class Occupancy
    {
        public Bounds bounds;
        public int count;
        public void Add(Vector3 center, Vector3 size)
        {
            var b = new Bounds(center, size);
            if (count == 0) bounds = b; else bounds.Encapsulate(b);
            count++;
        }
    }

    static Collider[] Query(Vector3 center, Vector3 size)
    {
        return Physics.OverlapBox(center, size * 0.5f, Quaternion.identity,
            Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
    }

    static void Scan(StringBuilder report, string name, Vector3 min, Vector3 max,
        HashSet<Collider> structure)
    {
        report.AppendLine("\n" + name + " min=" + min.ToString("F3") + " max=" + max.ToString("F3"));
        Vector3 dimensions = max - min;
        int nx = Mathf.CeilToInt(dimensions.x / Cell);
        int ny = Mathf.CeilToInt(dimensions.y / Cell);
        int nz = Mathf.CeilToInt(dimensions.z / Cell);
        var size = new Vector3(dimensions.x / nx, dimensions.y / ny, dimensions.z / nz);
        var totals = new Dictionary<Collider, Occupancy>();
        report.AppendLine("Occupied cell ranges by Z slice (approximate world metres, not exact mesh bounds):");
        for (int iz = 0; iz < nz; iz++)
        {
            float z = min.z + (iz + 0.5f) * size.z;
            var sliceCenter = new Vector3((min.x + max.x) * .5f, (min.y + max.y) * .5f, z);
            if (!Query(sliceCenter, new Vector3(dimensions.x, dimensions.y, size.z)).Any(structure.Contains)) continue;
            var slice = new Dictionary<Collider, Occupancy>();
            for (int ix = 0; ix < nx; ix++)
            for (int iy = 0; iy < ny; iy++)
            {
                var p = new Vector3(min.x + (ix + .5f) * size.x,
                    min.y + (iy + .5f) * size.y, z);
                foreach (var col in Query(p, size))
                {
                    if (!structure.Contains(col)) continue;
                    if (!slice.TryGetValue(col, out var a)) slice[col] = a = new Occupancy();
                    if (!totals.TryGetValue(col, out var b)) totals[col] = b = new Occupancy();
                    a.Add(p, size); b.Add(p, size);
                }
            }
            foreach (var pair in slice.OrderBy(p => PathOf(p.Key.transform)))
            {
                var a = pair.Value;
                report.AppendLine($"{PathOf(pair.Key.transform)} | min={a.bounds.min:F3} max={a.bounds.max:F3} cells={a.count}");
            }
        }
        report.AppendLine("SUMMARY:");
        if (totals.Count == 0) report.AppendLine("No Warehouse B/Building collider detected by sampled overlap queries.");
        foreach (var pair in totals.OrderBy(p => PathOf(p.Key.transform)))
        {
            var a = pair.Value;
            report.AppendLine($"{PathOf(pair.Key.transform)} | occupied min={a.bounds.min:F3} max={a.bounds.max:F3} cells={a.count}");
        }
    }

    [MenuItem("Drone Delivery/M1 M2/4 Diagnose Warehouse B entrance")]
    public static void Diagnose()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
        { Debug.LogError("Stop Play Mode before diagnosing."); return; }
        var s = SceneManager.GetActiveScene();
        if (s.path != ScenePath || SceneManager.sceneCount != 1)
        { Debug.LogError("Open only TwoWarehouseDelivery.unity before diagnosing."); return; }
        var warehouse = s.GetRootGameObjects().FirstOrDefault(o => o.name == "Warehouse B");
        var marker = s.GetRootGameObjects().FirstOrDefault(o => o.name == "WarehouseBEntrance");
        var building = warehouse ? warehouse.transform.Find("Building") : null;
        if (!building || !marker || Vector3.Distance(marker.transform.position, new Vector3(34f,3f,107.4f)) > .05f)
        { Debug.LogError("Expected Warehouse B/Building or entrance marker missing or moved."); return; }
        Physics.SyncTransforms();
        var structure = new HashSet<Collider>(building.GetComponentsInChildren<Collider>()
            .Where(c => c.enabled && !c.isTrigger && (Physics.DefaultRaycastLayers & (1 << c.gameObject.layer)) != 0));
        var report = new StringBuilder();
        report.AppendLine("READ ONLY: Warehouse B doorway diagnostic / " + s.path);
        report.AppendLine("Physics overlap cells <= 0.20 m. Reported ranges include entire hit cells, may combine disconnected parts, and are not exact surface coordinates. No changes to scene or assets.");
        report.AppendLine("Active solid Building colliders: " + structure.Count);
        string[] known = {"Bldg_SteelFrame_S_001", "Bldg_SteelFrame_Bottom", "Bldg_Screw_002", "Bldg_SteelFrame_L_010", "Bldg_Skirt_001"};
        foreach (string n in known)
        {
            var matching = structure.Where(c => c.name == n).ToArray();
            if (matching.Length == 0) report.AppendLine("Not found as active solid collider: " + n);
            foreach (var col in matching)
            {
                var mesh = col as MeshCollider;
                report.AppendLine($"{PathOf(col.transform)} | {col.GetType().Name} | full bounds min={col.bounds.min:F3} max={col.bounds.max:F3} | mesh readable={(mesh && mesh.sharedMesh ? mesh.sharedMesh.isReadable.ToString() : "n/a")}");
            }
        }
        // Same nominal doorway and flight-height corridor as the existing validator.
        Scan(report, "DOORWAY", new Vector3(31.005f,.01f,107.24f), new Vector3(36.995f,4.49f,107.56f), structure);
        Scan(report, "CORRIDOR 8", new Vector3(31.005f,1.49f,100.97f), new Vector3(36.995f,3.772f,119.53f), structure);
        string path = Path.Combine("Library", "M1M2-warehouse-b-diagnostic.txt");
        File.WriteAllText(path, report.ToString());
        Debug.Log("Warehouse B diagnostic written: " + Path.GetFullPath(path));
    }
}
