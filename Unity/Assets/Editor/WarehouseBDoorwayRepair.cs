using System;
using System.Collections.Generic;
using System.Linq;
using Unity.Collections;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.SceneManagement;

// Scene-specific repair based on M1M2-warehouse-b-meshes.txt.
// Creates independent mesh assets; never changes Building.fbx or scene file on disk.
public static class WarehouseBDoorwayRepair
{
    const string Source = "Assets/UnityWarehouseSceneHDRP/Scene_Warehouse/Background/Models/Building.fbx";
    const string Folder = "Assets/M1M2GeneratedMeshes";
    const float Shift = 1.25f;
    const string Label = "Repair Warehouse B doorway";
    sealed class Spec
    {
        public string name; public int vertices, triangles, moved; public float zMax;
        public Spec(string n,int v,int t,int m,float z) { name=n;vertices=v;triangles=t;moved=m;zMax=z; }
    }
    static readonly Spec[] Specs = {
        new Spec("Bldg_SteelFrame_S_001",714,696,36,108f),
        new Spec("Bldg_SteelFrame_Bottom",1861,1632,73,108f),
        new Spec("Bldg_Screw_002",650,1120,650,110f),
        new Spec("Bldg_SteelFrame_L_010",3331,3652,437,108f),
        new Spec("Bldg_Skirt_001",56,60,14,108.9f)
    };
    sealed class Change
    {
        public MeshFilter filter; public MeshCollider collider; public Mesh mesh;
        public string assetPath;
    }
    static void Require(bool value,string message) { if (!value) throw new InvalidOperationException(message); }
    static bool Selected(Vector3 p,Spec s) => p.x>35.7f && p.x<36.3f && p.z>107.2f && p.z<s.zMax;
    static void CheckTransform(Transform t)
    {
        // Exported world transforms: 180 degree yaw, translation (68,0,174.5).
        // The screw mesh alone has uniform scale 2.012611.
        Matrix4x4 m=t.localToWorldMatrix;
        float scale=t.name=="Bldg_Screw_002" ? 2.012611f : 1f;
        Matrix4x4 expected=Matrix4x4.TRS(new Vector3(68,0,174.5f),Quaternion.Euler(0,180,0),Vector3.one*scale);
        for(int i=0;i<16;i++) Require(Mathf.Abs(m[i]-expected[i])<0.001f,"World transform differs from export: "+t.name);
    }
    static Mesh Build(Mesh original,Transform transform,Spec spec)
    {
        Mesh result=null;
        try
        {
            using (var input=MeshUtility.AcquireReadOnlyMeshData(original))
            {
                var src=input[0];
                Require(src.vertexCount==spec.vertices && src.subMeshCount==1,"Unexpected mesh layout: "+spec.name);
                var sub=src.GetSubMesh(0);
                Require(sub.topology==MeshTopology.Triangles && sub.indexCount==spec.triangles*3,"Unexpected triangle count: "+spec.name);
                Require(src.GetVertexAttributeFormat(VertexAttribute.Position)==VertexAttributeFormat.Float32 && src.GetVertexAttributeDimension(VertexAttribute.Position)==3,"Expected Float32 positions: "+spec.name);
                var attrs=original.GetVertexAttributes();
                int stream=src.GetVertexAttributeStream(VertexAttribute.Position);
                int offset=src.GetVertexAttributeOffset(VertexAttribute.Position);
                int stride=src.GetVertexBufferStride(stream);
                var positions=new NativeArray<Vector3>(src.vertexCount,Allocator.TempJob);
                try
                {
                    src.GetVertices(positions);
                    var changed=new List<int>();
                    Vector3 delta=transform.InverseTransformVector(Vector3.right*Shift);
                    for(int i=0;i<positions.Length;i++)
                    {
                        Vector3 world=transform.TransformPoint(positions[i]);
                        if(!Selected(world,spec)) continue;
                        positions[i]+=delta;
                        Require(transform.TransformPoint(positions[i]).x>37.05f,"Insufficient repaired X clearance: "+spec.name);
                        changed.Add(i);
                    }
                    Require(changed.Count==spec.moved,"Expected "+spec.moved+" edited vertices, found "+changed.Count+": "+spec.name);
                    // Copy every vertex stream (including normals, UVs, tangents and colors) and index buffer.
                    var output=Mesh.AllocateWritableMeshData(1);
                    bool consumed=false;
                    try
                    {
                        var dst=output[0];
                        dst.SetVertexBufferParams(src.vertexCount,attrs);
                        Require(dst.vertexBufferCount==src.vertexBufferCount,"Vertex stream count changed: "+spec.name);
                        foreach(var attr in attrs)
                        {
                            Require(dst.GetVertexAttributeOffset(attr.attribute)==src.GetVertexAttributeOffset(attr.attribute) &&
                                dst.GetVertexAttributeStream(attr.attribute)==src.GetVertexAttributeStream(attr.attribute) &&
                                dst.GetVertexAttributeFormat(attr.attribute)==src.GetVertexAttributeFormat(attr.attribute) &&
                                dst.GetVertexAttributeDimension(attr.attribute)==src.GetVertexAttributeDimension(attr.attribute),"Vertex attribute layout changed: "+spec.name);
                        }
                        for(int j=0;j<src.vertexBufferCount;j++)
                        {
                            Require(dst.GetVertexBufferStride(j)==src.GetVertexBufferStride(j),"Vertex stride changed: "+spec.name);
                            var a=src.GetVertexData<byte>(j); var b=dst.GetVertexData<byte>(j);
                            Require(a.Length==b.Length,"Vertex buffer size changed: "+spec.name);
                            NativeArray<byte>.Copy(a,b);
                        }
                        var bytes=dst.GetVertexData<byte>(stream);
                        foreach(int i in changed)
                        {
                            Vector3 p=positions[i];
                            WriteFloat(bytes,i*stride+offset,p.x);
                            WriteFloat(bytes,i*stride+offset+4,p.y);
                            WriteFloat(bytes,i*stride+offset+8,p.z);
                        }
                        if(src.indexFormat==IndexFormat.UInt16)
                        {
                            var a=src.GetIndexData<ushort>(); dst.SetIndexBufferParams(a.Length,IndexFormat.UInt16);
                            NativeArray<ushort>.Copy(a,dst.GetIndexData<ushort>());
                        }
                        else
                        {
                            var a=src.GetIndexData<uint>(); dst.SetIndexBufferParams(a.Length,IndexFormat.UInt32);
                            NativeArray<uint>.Copy(a,dst.GetIndexData<uint>());
                        }
                        var bounds=new Bounds(positions[0],Vector3.zero);
                        for(int i=1;i<positions.Length;i++) bounds.Encapsulate(positions[i]);
                        sub.bounds=bounds;
                        dst.subMeshCount=1;
                        dst.SetSubMesh(0,sub,MeshUpdateFlags.DontRecalculateBounds);
                        result=new Mesh { name=spec.name+"_M1M2_Doorway" };
                        Mesh.ApplyAndDisposeWritableMeshData(output,result,MeshUpdateFlags.DontRecalculateBounds);
                        consumed=true;
                        result.bounds=bounds;
                    }
                    finally { if(!consumed) output.Dispose(); }
                }
                finally { positions.Dispose(); }
            }
            return result;
        }
        catch { if(result) UnityEngine.Object.DestroyImmediate(result); throw; }
    }
    static void WriteFloat(NativeArray<byte> bytes,int offset,float value)
    {
        byte[] b=BitConverter.GetBytes(value);
        for(int i=0;i<4;i++) bytes[offset+i]=b[i];
    }
    [MenuItem("Drone Delivery/M1 M2/6 Repair Warehouse B entrance (unsaved)")]
    public static void Run()
    {
        var scene=SceneManager.GetActiveScene();
        var changes=new List<Change>();
        int undo=-1;
        try
        {
            Require(!EditorApplication.isPlayingOrWillChangePlaymode && SceneManager.sceneCount==1 && scene.path=="Assets/Scenes/TwoWarehouseDelivery.unity","Open only TwoWarehouseDelivery in Edit Mode.");
            var root=scene.GetRootGameObjects().Single(o=>o.name=="Warehouse B");
            var building=root.transform.Find("Building");
            Require(building!=null,"Warehouse B/Building missing.");
            Require(root.transform.Find("M1 M2 upgrade")!=null,"Apply the M1/M2 layout first.");
            var marker=scene.GetRootGameObjects().Single(o=>o.name=="WarehouseBEntrance");
            Require(Vector3.Distance(marker.transform.position,new Vector3(34,3,107.4f))<0.01f,"Entrance differs from export.");
            var all=building.GetComponentsInChildren<MeshCollider>(true);
            foreach(var spec in Specs)
            {
                var c=all.Single(x=>x.name==spec.name && x.enabled && x.gameObject.activeInHierarchy && !x.isTrigger);
                var mf=c.GetComponent<MeshFilter>(); var mr=c.GetComponent<MeshRenderer>();
                Require(mf && mr && mr.enabled && c.sharedMesh && mf.sharedMesh==c.sharedMesh,"Expected matching renderer/collider meshes: "+spec.name);
                Require(AssetDatabase.GetAssetPath(c.sharedMesh)==Source && c.sharedMesh.name==spec.name,"Original source differs or repair already applied: "+spec.name);
                Require(!c.convex && !c.attachedRigidbody,"Expected static non-convex mesh: "+spec.name);
                CheckTransform(c.transform);
                changes.Add(new Change { filter=mf,collider=c,mesh=Build(c.sharedMesh,c.transform,spec) });
            }
            if(!EditorUtility.DisplayDialog(Label,"Create five independent mesh assets and assign them to Warehouse B only? The existing unsaved layout is preserved. Building.fbx and mission markers are unchanged. Undo restores the mesh references; generated assets remain.","Repair","Cancel")) return;
            if(!AssetDatabase.IsValidFolder(Folder)) Require(!string.IsNullOrEmpty(AssetDatabase.CreateFolder("Assets","M1M2GeneratedMeshes")),"Cannot create generated asset folder.");
            foreach(var ch in changes)
            {
                ch.assetPath=AssetDatabase.GenerateUniqueAssetPath(Folder+"/"+ch.mesh.name+".asset");
                AssetDatabase.CreateAsset(ch.mesh,ch.assetPath);
                Require(AssetDatabase.LoadAssetAtPath<Mesh>(ch.assetPath)==ch.mesh,"Could not create asset: "+ch.assetPath);
            }
            foreach(var ch in changes) AssetDatabase.SaveAssetIfDirty(ch.mesh);
            Undo.IncrementCurrentGroup(); undo=Undo.GetCurrentGroup(); Undo.SetCurrentGroupName(Label);
            foreach(var ch in changes)
            {
                Undo.RegisterCompleteObjectUndo(ch.filter,Label);
                Undo.RegisterCompleteObjectUndo(ch.collider,Label);
                ch.filter.sharedMesh=ch.mesh;
                ch.collider.sharedMesh=null;
                ch.collider.sharedMesh=ch.mesh;
                PrefabUtility.RecordPrefabInstancePropertyModifications(ch.filter);
                PrefabUtility.RecordPrefabInstancePropertyModifications(ch.collider);
                EditorUtility.SetDirty(ch.filter); EditorUtility.SetDirty(ch.collider);
            }
            Physics.SyncTransforms();
            EditorSceneManager.MarkSceneDirty(scene);
            Undo.CollapseUndoOperations(undo);
            Debug.Log("Warehouse B entrance repair applied UNSAVED: 5 mesh assets, 1210 edited vertices. Run 3 Validate revised layout; inspect the entrance before saving. Assets: "+Folder);
        }
        catch(Exception e)
        {
            if(undo>=0) Undo.RevertAllDownToGroup(undo);
            foreach(var ch in changes) if(!string.IsNullOrEmpty(ch.assetPath) && AssetDatabase.LoadAssetAtPath<Mesh>(ch.assetPath)==ch.mesh) AssetDatabase.DeleteAsset(ch.assetPath);
            Debug.LogError("Warehouse B doorway repair stopped: "+e);
        }
        finally
        {
            foreach(var ch in changes) if(ch.mesh && !EditorUtility.IsPersistent(ch.mesh)) UnityEngine.Object.DestroyImmediate(ch.mesh);
        }
    }
}
