using System;
using System.Globalization;
using System.IO;
using System.Linq;
using Unity.Collections;
using UnityEditor;
using UnityEngine;
using UnityEngine.SceneManagement;

// Read-only export. Does not modify scene, meshes, import settings or Assets.
public static class WarehouseBMeshExport
{
    static readonly string[] Names = {
        "Bldg_SteelFrame_S_001", "Bldg_SteelFrame_Bottom", "Bldg_Screw_002",
        "Bldg_SteelFrame_L_010", "Bldg_Skirt_001"
    };
    static string F(float value) => value.ToString("R", CultureInfo.InvariantCulture);
    static string V(Vector3 v) => F(v.x) + " " + F(v.y) + " " + F(v.z);

    static void ExportMesh(StreamWriter w, Transform t, Mesh m, string role)
    {
        w.WriteLine("MESH " + t.name + " " + role);
        w.WriteLine("ASSET " + AssetDatabase.GetAssetPath(m));
        w.WriteLine("MESH_NAME " + m.name);
        w.WriteLine("WORLD_MATRIX " + string.Join(" ", Enumerable.Range(0,16).Select(i => F(t.localToWorldMatrix[i]))));
        using (var snapshot = MeshUtility.AcquireReadOnlyMeshData(m))
        {
            var data = snapshot[0];
            using (var verts = new NativeArray<Vector3>(data.vertexCount, Allocator.TempJob))
            {
                data.GetVertices(verts);
                w.WriteLine("VERTICES " + verts.Length + " (world xyz; zero-based indices)");
                for (int i = 0; i < verts.Length; i++)
                    w.WriteLine("v " + V(t.TransformPoint(verts[i])));
            }
            for (int s = 0; s < data.subMeshCount; s++)
            {
                var desc = data.GetSubMesh(s);
                if (desc.topology != MeshTopology.Triangles || desc.indexCount % 3 != 0)
                    throw new InvalidOperationException("Unexpected non-triangle topology: " + t.name);
                using (var indices = new NativeArray<int>(desc.indexCount, Allocator.TempJob))
                {
                    data.GetIndices(indices, s, true);
                    w.WriteLine("SUBMESH " + s + " TRIANGLES " + (indices.Length / 3));
                    for (int i = 0; i < indices.Length; i += 3)
                        w.WriteLine("f " + indices[i] + " " + indices[i+1] + " " + indices[i+2]);
                }
            }
        }
        w.WriteLine("END_MESH");
    }

    [MenuItem("Drone Delivery/M1 M2/5 Export Warehouse B mesh geometry")]
    public static void Run()
    {
        string path = Path.GetFullPath(Path.Combine("Library", "M1M2-warehouse-b-meshes.txt"));
        string temp = path + ".tmp";
        try
        {
            var scene = SceneManager.GetActiveScene();
            if (EditorApplication.isPlayingOrWillChangePlaymode || SceneManager.sceneCount != 1 ||
                scene.path != "Assets/Scenes/TwoWarehouseDelivery.unity")
                throw new InvalidOperationException("Open only TwoWarehouseDelivery in Edit Mode.");
            var root = scene.GetRootGameObjects().Single(o => o.name == "Warehouse B");
            var building = root.transform.Find("Building");
            if (!building) throw new InvalidOperationException("Warehouse B/Building missing.");
            var all = building.GetComponentsInChildren<MeshCollider>(true);
            using (var w = new StreamWriter(temp, false))
            {
                w.WriteLine("READ ONLY; Unity world positions in metres; face indices local to each MESH block.");
                w.WriteLine("Scene " + scene.path + " / Unity " + Application.unityVersion);
                foreach (string n in Names)
                {
                    var c = all.Single(x => x.name == n && x.enabled && x.gameObject.activeInHierarchy && !x.isTrigger);
                    if (!c.sharedMesh) throw new InvalidOperationException("No collider mesh: " + n);
                    var mf = c.GetComponent<MeshFilter>();
                    var mr = c.GetComponent<MeshRenderer>();
                    bool same = mf && mf.sharedMesh == c.sharedMesh;
                    w.WriteLine("OBJECT " + n + " renderer=" + (mr && mr.enabled) + " same_render_collision_mesh=" + same);
                    if (mr) foreach (var mat in mr.sharedMaterials)
                        w.WriteLine("MATERIAL " + (mat ? AssetDatabase.GetAssetPath(mat) + " / " + mat.name : "null"));
                    ExportMesh(w, c.transform, c.sharedMesh, same ? "render_and_collision" : "collision");
                    if (!same && mf && mf.sharedMesh) ExportMesh(w, mf.transform, mf.sharedMesh, "render");
                }
                w.WriteLine("EXPORT_COMPLETE");
            }
            File.Copy(temp, path, true);
            File.Delete(temp);
            Debug.Log("Warehouse B mesh export complete: " + path);
        }
        catch (Exception e)
        {
            if (File.Exists(temp)) File.Delete(temp);
            Debug.LogError("Warehouse B mesh export failed (no scene changes): " + e);
        }
    }
}
