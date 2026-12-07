using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;
using Object = UnityEngine.Object;

// Editor-only scene upgrade for the 51acba5 two-warehouse builder layout.
// Rack-fit revision: use locally measured full-height, long shelf prefab.
// Does not save the scene, modify source prefabs, or change mission/sensor scripts.
public static class WarehouseM1M2Upgrade
{
    const string ScenePath = "Assets/Scenes/TwoWarehouseDelivery.unity";
    const string Menu = "Drone Delivery/M1 M2/";
    const string Background = "Assets/UnityWarehouseSceneHDRP/Scene_Warehouse/Background/Prefabs/";
    const string Movable = "Assets/UnityWarehouseSceneHDRP/Scene_Warehouse/Movable/Prefabs/";
    const string Generated = "M1 M2 upgrade";
    const string ReportPath = "Library/M1M2-course-report.txt";
    static readonly Vector3 Half = new Vector3(1.55f, 1.141f, 1.55f);
    static readonly Vector3 Offset = new Vector3(0, -.369f, 0);
    // Candidate fixture only. ROS never consumes this route.
    static readonly Vector3[] Route = {
        P(34,50), P(34,55), P(34,72), P(42,72), P(42,87),
        P(27,87), P(27,101), P(34,101), P(34,119.5f)
    };
    static Vector3 P(float x,float z) => new Vector3(x,3,z);
    static readonly string[] OldYard = {"Parked forklift", "Static pallet stack", "Palletised cargo", "Tall box stack", "Box stack seam", "Yard lane marking"};
    static readonly string[] Props = {"Shelf", "Pallet", "Cardboard_A1", "Cardboard_A2", "Cardboard_A3", "Cardboard_B1", "Cardboard_B2", "Cardboard_B3", "Cardboard_C1", "Cardboard_C2", "Cardboard_C3", "Forklift", "Reachlift", "Trolley", "PlasticBox_A", "PlasticBox_B", "Palletrobot", "Worker", "Pedestal"};
    sealed class Context { public Scene scene; public GameObject a,b,yard; public WarehouseCourse course; public Transform exit, entrance; }
    static GameObject Root(Scene s,string name) => s.GetRootGameObjects().SingleOrDefault(o=>o.name==name);
    static Transform Marker(Scene s,string name) => s.GetRootGameObjects().SelectMany(o=>o.GetComponentsInChildren<Transform>(true)).SingleOrDefault(t=>t.name==name);
    static void Require(bool condition,string message) { if(!condition) throw new InvalidOperationException(message); }
    static Context GetContext(bool inspectionOnly = false)
    {
        Require(!EditorApplication.isPlayingOrWillChangePlaymode,"Stop Play first.");
        var s=SceneManager.GetActiveScene();
        Require(s.path==ScenePath && SceneManager.sceneCount==1,"Open only "+ScenePath+" before using this tool.");
        var c=new Context {scene=s,a=Root(s,"Warehouse A"),b=Root(s,"Warehouse B"),yard=Root(s,"Static loading yard"),course=Object.FindAnyObjectByType<WarehouseCourse>(),exit=Marker(s,"WarehouseAExit"),entrance=Marker(s,"WarehouseBEntrance")};
        Require(c.a && c.b && c.yard && c.course && c.exit && c.entrance,"Required roots, course or markers missing.");
        Require(c.course.drone && c.course.package && c.course.deliveryVolume,"Core course references missing (drone, package or delivery volume).");
        if (inspectionOnly) { Physics.SyncTransforms(); return c; }
        Require(c.course.packageSupports!=null && c.course.packageSupports.Length>0 && c.course.packageSupports.All(x=>x),"Package support references missing. Run inspection and resolve missing supports before Apply or Validate.");
        Require(new[]{c.a,c.b,c.yard}.All(o=>Vector3.Distance(o.transform.lossyScale,Vector3.one)<.001f),"Unexpected root scale; inspect first.");
        Physics.SyncTransforms();
        foreach(var pair in new[]{(c.exit.position,P(34,67.1f)),(c.entrance.position,P(34,107.4f)),(c.course.drone.transform.position,new Vector3(34,2,50)),(c.course.package.transform.position,new Vector3(34,.45f,55)),(c.course.deliveryVolume.bounds.center,new Vector3(34,.9f,119.5f))})
            Require(Vector3.Distance(pair.Item1,pair.Item2)<.15f,"Saved geometry differs from builder coordinates: "+pair.Item1+" expected "+pair.Item2+". Inspect before adapting layout.");
        return c;
    }
    static string PathOf(Transform t) => t.parent ? PathOf(t.parent)+"/"+t.name : t.name;
    static Bounds Visual(GameObject o)
    {
        var rs=o.GetComponentsInChildren<MeshRenderer>(true).Where(r=>r.gameObject.activeInHierarchy && r.enabled && !r.name.ToLowerInvariant().Contains("shadow")).ToArray();
        Require(rs.Length>0,"No active mesh renderers: "+o.name);
        Bounds b=rs[0].bounds; foreach(var r in rs) b.Encapsulate(r.bounds); return b;
    }
    static bool Named(string name,string prefix) => name==prefix || name.StartsWith(prefix+" ",StringComparison.Ordinal) || name.StartsWith(prefix+"_",StringComparison.Ordinal) || name.StartsWith(prefix+"(",StringComparison.Ordinal);
    static bool Protected(GameObject o,Context c)
    {
        if(c.course.drone.transform.IsChildOf(o.transform)||c.course.package.transform.IsChildOf(o.transform)||c.course.deliveryVolume.transform.IsChildOf(o.transform)||(c.course.packageSupports ?? Array.Empty<Collider>()).Any(x=>x && x.transform.IsChildOf(o.transform))) return true;
        return o.GetComponentInChildren<Camera>(true)||o.GetComponentInChildren<Light>(true)||o.GetComponentInChildren<WarehouseCourse>(true)||o.GetComponentsInChildren<Transform>(true).Any(t=>new[]{"DroneStart","PickupPoint","DeliveryPoint","WarehouseAExit","WarehouseBEntrance","Building","Building_Collider"}.Contains(t.name));
    }
    static bool IsProp(GameObject o)
    {
        string source=PrefabUtility.GetPrefabAssetPathOfNearestInstanceRoot(o);
        if(!string.IsNullOrEmpty(source) && Props.Contains(System.IO.Path.GetFileNameWithoutExtension(source)) && PrefabUtility.GetNearestPrefabInstanceRoot(o)==o) return true;
        // Builder duplicates can be unpacked: exact name or common Unity instance suffix only.
        return Props.Any(p=>Named(o.name,p)) && (PrefabUtility.GetNearestPrefabInstanceRoot(o)==null || PrefabUtility.GetNearestPrefabInstanceRoot(o)==o);
    }
    static List<GameObject> OldInterior(GameObject root,float zMin,float zMax,Context c)
    {
        var result=new List<GameObject>();
        foreach(var t in root.GetComponentsInChildren<Transform>(false))
        {
            var o=t.gameObject;
            if(o==root || !IsProp(o) || Protected(o,c) || result.Any(p=>t.IsChildOf(p.transform))) continue;
            // Never touch architectural meshes nested inside Building.
            bool inBuilding=false; for(var p=t.parent;p && p!=root.transform;p=p.parent) if(p.name=="Building" || p.name=="Building_Collider") inBuilding=true;
            if(inBuilding) continue;
            if(!o.GetComponentsInChildren<MeshRenderer>().Any(r=>r.enabled)) continue;
            Bounds b; try { b=Visual(o); } catch { continue; }
            if(b.max.z>=zMin && b.min.z<=zMax) result.Add(o);
        }
        return result;
    }
    static List<GameObject> OldObjects(Context c)
    {
        var list=OldInterior(c.a,45,65,c); list.AddRange(OldInterior(c.b,109,130,c));
        foreach(Transform t in c.yard.transform)
            if(t.gameObject.activeSelf && OldYard.Any(n=>Named(t.name,n)) && !Protected(t.gameObject,c)) list.Add(t.gameObject);
        return list;
    }
    static void Write(string text) { File.WriteAllText(ReportPath,text); Debug.Log("M1/M2 report: "+System.IO.Path.GetFullPath(ReportPath)); }
    [MenuItem(Menu+"1 Inspect existing scene")]
    public static void Inspect()
    {
        var c=GetContext(inspectionOnly: true); Physics.SyncTransforms(); var b=new StringBuilder();
        b.AppendLine("READ ONLY / "+c.scene.path+" / "+Application.unityVersion);
        b.AppendLine("Objects proposed for deactivation (review before Apply):");
        foreach(var o in OldObjects(c)) b.AppendLine(PathOf(o.transform));
        foreach(var root in new[]{c.a,c.b,c.yard})
        {
            b.AppendLine("\nROOT "+PathOf(root.transform));
            foreach(var t in root.GetComponentsInChildren<Transform>(true))
            {
                b.AppendLine($"{PathOf(t)} active={t.gameObject.activeInHierarchy} pos={t.position:F3} rot={t.eulerAngles:F2} scale={t.lossyScale:F3} layer={t.gameObject.layer}");
                foreach(var col in t.GetComponents<Collider>()) b.AppendLine($"  {col.GetType().Name} enabled={col.enabled} trigger={col.isTrigger} bounds={col.bounds}");
            }
        }
        b.AppendLine("\nCOURSE SUPPORT REFERENCES:");
        var supports=c.course.packageSupports ?? Array.Empty<Collider>();
        b.AppendLine("Support count: "+supports.Length);
        for(int i=0;i<supports.Length;i++)
        {
            var col=supports[i];
            b.AppendLine(col ? $"Element {i}: {PathOf(col.transform)} enabled={col.enabled} active={col.gameObject.activeInHierarchy} trigger={col.isTrigger} bounds={col.bounds}" : $"Element {i}: MISSING / NONE");
        }
        b.AppendLine("\nSCENE FLOOR / SUPPORT CANDIDATES (heuristic listing, not proof of floor coverage):");
        foreach(var root in c.scene.GetRootGameObjects())
            foreach(var col in root.GetComponentsInChildren<Collider>(true))
            {
                var bounds=col.bounds;
                if(col.name.IndexOf("floor",StringComparison.OrdinalIgnoreCase)>=0 || col.name.IndexOf("ground",StringComparison.OrdinalIgnoreCase)>=0 || col.name.IndexOf("asphalt",StringComparison.OrdinalIgnoreCase)>=0 || (bounds.size.x>=4 && bounds.size.z>=4 && bounds.min.y<=.3f && bounds.max.y<=.5f))
                    b.AppendLine($"{PathOf(col.transform)} {col.GetType().Name} enabled={col.enabled} active={col.gameObject.activeInHierarchy} trigger={col.isTrigger} layer={col.gameObject.layer} center={bounds.center:F3} size={bounds.size:F3}");
            }
        b.AppendLine("\nROOT SCALES AND MISSION POSITIONS:");
        foreach(var root in new[]{c.a,c.b,c.yard}) b.AppendLine($"{PathOf(root.transform)} scale={root.transform.lossyScale:F3}");
        b.AppendLine($"Exit={c.exit.position:F3} Entrance={c.entrance.position:F3} Drone={c.course.drone.transform.position:F3} Package={c.course.package.transform.position:F3}");
        b.AppendLine("Delivery bounds: "+c.course.deliveryVolume.bounds);
        AppendValidation(c,b); Write(b.ToString());
    }
    static GameObject New(string name,Transform parent)
    {
        var o=new GameObject(name); Undo.RegisterCreatedObjectUndo(o,"Create "+name); Undo.SetTransformParent(o.transform,parent,"Parent "+name); o.transform.localPosition=Vector3.zero; o.transform.localRotation=Quaternion.identity; o.transform.localScale=Vector3.one; return o;
    }
    static Material Mat(string name)
    { var m=AssetDatabase.LoadAssetAtPath<Material>("Assets/Materials/"+name+".mat"); Require(m,"Missing course material "+name); return m; }
    static GameObject Prefab(string path)
    { var p=AssetDatabase.LoadAssetAtPath<GameObject>(path); Require(p,"Missing prefab "+path); return p; }
    static void SetLayer(GameObject o) { foreach(var t in o.GetComponentsInChildren<Transform>(true)) t.gameObject.layer=0; }
    static GameObject Place(string path,string name,Transform parent,float x,float y,float z,float yaw,bool meshCollision)
    {
        var prefab=Prefab(path); var o=(GameObject)PrefabUtility.InstantiatePrefab(prefab,parent);
        Undo.RegisterCreatedObjectUndo(o,"Place "+name); o.name=name; o.transform.SetPositionAndRotation(new Vector3(x,y,z),Quaternion.Euler(0,yaw,0));
        // Keep source prefab scale; bounds alignment compensates for off-centre pivots.
        SetLayer(o);
        foreach(var a in o.GetComponentsInChildren<Animator>(true)) { Undo.RecordObject(a,"Freeze animator"); a.enabled=false; PrefabUtility.RecordPrefabInstancePropertyModifications(a); }
        foreach(var a in o.GetComponentsInChildren<MonoBehaviour>(true)) if(a) { Undo.RecordObject(a,"Freeze prop script"); a.enabled=false; PrefabUtility.RecordPrefabInstancePropertyModifications(a); }
        foreach(var rb in o.GetComponentsInChildren<Rigidbody>(true)) { Undo.RecordObject(rb,"Freeze prop"); rb.isKinematic=true; rb.useGravity=false; PrefabUtility.RecordPrefabInstancePropertyModifications(rb); }
        foreach(var col in o.GetComponentsInChildren<Collider>(true)) { Undo.RecordObject(col,"Replace prop collider"); col.enabled=false; PrefabUtility.RecordPrefabInstancePropertyModifications(col); }
        var bounds=Visual(o); o.transform.position+=new Vector3(x-bounds.center.x,y-bounds.min.y,z-bounds.center.z); bounds=Visual(o);
        if(meshCollision)
        {
            // Per-render-mesh collision avoids a single box closing shelf openings or fork gaps.
            foreach(var r in o.GetComponentsInChildren<MeshRenderer>().Where(r=>r.enabled && !r.name.ToLowerInvariant().Contains("shadow")))
            {
                var f=r.GetComponent<MeshFilter>(); if(!f || !f.sharedMesh) continue;
                var mc=Undo.AddComponent<MeshCollider>(r.gameObject); mc.sharedMesh=f.sharedMesh; mc.convex=false; mc.isTrigger=false;
            }
            Require(o.GetComponentsInChildren<MeshCollider>().Any(col=>col.enabled && col.sharedMesh),"No mesh collider for "+name);
        }
        else
        {
            // One tight AABB for a solid carton/pallet; not a box spanning a whole passage.
            var hit=New(name+" solid collider",parent); hit.transform.position=bounds.center;
            var box=Undo.AddComponent<BoxCollider>(hit); box.size=Divide(bounds.size,hit.transform.lossyScale);
            Require(Quaternion.Angle(hit.transform.rotation,Quaternion.identity)<.1f,"Collider parent must be world aligned.");
        }
        foreach(var t in o.GetComponentsInChildren<Transform>(true)) PrefabUtility.RecordPrefabInstancePropertyModifications(t.gameObject);
        PrefabUtility.RecordPrefabInstancePropertyModifications(o.transform); return o;
    }
    static Vector3 Divide(Vector3 a,Vector3 b)=>new Vector3(a.x/Mathf.Abs(b.x),a.y/Mathf.Abs(b.y),a.z/Mathf.Abs(b.z));
    static Transform Group(Transform root,string name)
    { var g=New(name,root); g.transform.SetPositionAndRotation(Vector3.zero,Quaternion.identity); g.transform.localScale=Divide(Vector3.one,root.lossyScale); return g.transform; }
    static void Stripe(Transform p,string name,float x,float z,float w,float d,Material m,float y)
    {
        var o=GameObject.CreatePrimitive(PrimitiveType.Cube); Undo.RegisterCreatedObjectUndo(o,"Create floor marking"); o.name=name;
        Undo.SetTransformParent(o.transform,p,"Parent marking"); o.transform.position=new Vector3(x,y,z); o.transform.rotation=Quaternion.identity; o.transform.localScale=Divide(new Vector3(w,.008f,d),p.lossyScale);
        Undo.DestroyObjectImmediate(o.GetComponent<Collider>()); o.GetComponent<Renderer>().sharedMaterial=m;
    }
    static void Bay(Transform p,string name,float x,float z,float w,float d,Material m,float y)
    { Stripe(p,name+" left",x-w/2,z,.09f,d,m,y); Stripe(p,name+" right",x+w/2,z,.09f,d,m,y); Stripe(p,name+" front",x,z-d/2,w,.09f,m,y); Stripe(p,name+" back",x,z+d/2,w,.09f,m,y); }
    static void Label(Transform p,string text,float x,float z,float y)
    {
        var o=New(text,p); o.transform.SetPositionAndRotation(new Vector3(x,y,z),Quaternion.Euler(90,0,0));
        var label=Undo.AddComponent<TMPro.TextMeshPro>(o); label.text=text; label.fontSize=3; label.color=Color.white; label.alignment=TMPro.TextAlignmentOptions.Center; label.rectTransform.sizeDelta=new Vector2(8,1.5f);
    }
    static void Rack(Transform p,string name,float x,float z)
    {
        var rack=Place(Background+"Shelf.prefab",name,p,x,0,z,0,true); var b=Visual(rack);
        if(b.size.x>b.size.z) { rack.transform.rotation=Quaternion.Euler(0,90,0); b=Visual(rack); rack.transform.position+=new Vector3(x-b.center.x,-b.min.y,z-b.center.z); b=Visual(rack); }
        PrefabUtility.RecordPrefabInstancePropertyModifications(rack.transform);
        // Measured source rack: approximately 1.14 x 7.06 x 15.52 m (X/Y/Z).
        // Keep original scale; allocate a longer bay and check the actual bounds.
        Require(b.size.x<=3.5f && b.size.z<=16.0f && b.size.y<=7.5f,
            "Shelf at source scale does not fit revised bay: "+b.size);
        bool inA = p.parent.name == "Warehouse A";
        float minX = inA ? 6.05f : 24.70f;
        float maxX = inA ? 43.30f : 61.95f;
        float minZ = inA ? 2.55f : 107.55f;
        float maxZ = inA ? 66.95f : 171.95f;
        Require(b.min.x>=minX+.10f && b.max.x<=maxX-.10f &&
                b.min.z>=minZ+.10f && b.max.z<=maxZ-.10f,
            "Shelf overlaps warehouse wall or lies outside its interior: "+name+" "+b);
        Debug.Log("M1/M2 rack "+name+" bounds: "+b);
    }
    static float PalletLoad(Transform parent,string name,float x,float z,float target)
    {
        var load=Group(parent,name); var pallet=Place(Background+"Pallet.prefab",name+" pallet",load,x,0,z,0,false); var pb=Visual(pallet);
        Require(pb.size.x>=.6f && pb.size.x<=2.0f && pb.size.z>=.6f && pb.size.z<=2.5f && pb.size.y<.5f,"Unexpected pallet scale: "+pb.size);
        // Measure actual carton assets locally. Temporary samples are destroyed before saving.
        string best=null; float bestVolume=0;
        foreach(string id in new[]{"A1","A2","A3","B1","B2","B3","C1","C2","C3"})
        {
            var path=Background+"Cardboard_"+id+".prefab"; var sample=(GameObject)PrefabUtility.InstantiatePrefab(Prefab(path),load); Undo.RegisterCreatedObjectUndo(sample,"Measure carton");
            var s=Visual(sample).size; Undo.DestroyObjectImmediate(sample);
            if(s.x<=pb.size.x+.02f && s.z<=pb.size.z+.02f && s.y>=.20f && s.y<=1.25f && s.x>=.2f && s.z>=.2f && s.x*s.y*s.z>bestVolume) { best=path; bestVolume=s.x*s.y*s.z; }
        }
        Require(best!=null,"No real-scale carton fits the pallet.");
        var first=Place(best,name+" carton 1",load,x,pb.max.y,z,0,false); var cb=Visual(first);
        int nx=Mathf.Max(1,Mathf.FloorToInt((pb.size.x+.001f)/cb.size.x)), nz=Mathf.Max(1,Mathf.FloorToInt((pb.size.z+.001f)/cb.size.z));
        int levels=Mathf.Max(1,Mathf.CeilToInt((target-pb.max.y)/cb.size.y));
        Require(nx*nz*levels<=180 && levels<=12,"Carton stack excessive; use a different prefab.");
        // First centre carton remains only for a one-carton footprint; otherwise replace its complete load.
        if(nx*nz>1)
        {
            var collider=load.Find(name+" carton 1 solid collider"); Require(collider,"Carton collider missing"); Undo.DestroyObjectImmediate(collider.gameObject); Undo.DestroyObjectImmediate(first);
        }
        for(int k=0;k<levels;k++) for(int i=0;i<nx;i++) for(int j=0;j<nz;j++)
        {
            if(nx*nz==1 && k==0) continue;
            Place(best,$"{name} carton {k+1}-{i+1}-{j+1}",load,x+(i-(nx-1)*.5f)*cb.size.x,pb.max.y+k*cb.size.y,z+(j-(nz-1)*.5f)*cb.size.z,0,false);
        }
        return pb.max.y+levels*cb.size.y;
    }
    static void Tall(Transform p,string name,float x,float z)
    {
        var g=Group(p,name); float h=0;
        // Three separate real-scale pallet loads; no collider spanning the gaps between them.
        for(int i=-1;i<=1;i++) h=Mathf.Max(h,PalletLoad(g,name+" load "+(i+2),x+2.05f*i,z,2.35f));
        var b=Visual(g.gameObject); Require(b.size.x<=7f && b.size.z<=3f && h>=2.35f && h<=3.6f,"Tall group outside design bounds: "+b.size);
    }
    [MenuItem(Menu+"2 Apply proposed layout (unsaved)")]
    public static void Apply()
    {
        var c=GetContext(); Require(!c.scene.isDirty,"Save or discard unrelated scene edits before applying.");
        foreach(var root in new[]{c.a,c.b,c.yard}) Require(!root.transform.Find(Generated),"Upgrade already present; undo or restore the baseline before repeating.");
        var old=OldObjects(c);
        Require(old.Any(o=>o.transform.IsChildOf(c.yard.transform)&&o.name=="Tall box stack"),"Expected old yard obstacle missing; inspect saved layout first.");
        if(!EditorUtility.DisplayDialog("M1/M2 layout upgrade",$"This will deactivate {old.Count} recognized old props and create a new unsaved layout. Review the inspection report first. No buildings or mission markers are moved. Continue?","Apply","Cancel")) return;
        Undo.IncrementCurrentGroup(); int group=Undo.GetCurrentGroup(); Undo.SetCurrentGroupName("M1/M2 layout upgrade");
        try
        {
            var yellow=Mat("CourseYellow"); var blue=Mat("CourseBlue");
            foreach(var o in old) { Undo.RecordObject(o,"Retire old prop"); o.SetActive(false); PrefabUtility.RecordPrefabInstancePropertyModifications(o); }
            var a=Group(c.a.transform,Generated); var b=Group(c.b.transform,Generated); var y=Group(c.yard.transform,Generated);
            Rack(a,"A left rack",14,56); Rack(a,"A right rack",40,56);
            Rack(b,"B left rack",28,120); Rack(b,"B right rack",55,120);
            Bay(a,"Packing bay",19,52,6,4,yellow,.025f); Label(a,"PACKING",19,52,.045f);
            Bay(b,"Inspection bay",49,122,6,4,blue,.025f); Label(b,"INSPECTION",49,122,.045f);
            Bay(b,"Receiving staging",29,132,5,4,yellow,.025f); Label(b,"STAGING",29,132,.045f);
            PalletLoad(a,"Packing pallet",18,52,1.0f); PalletLoad(b,"Receiving pallet",28,132,1.0f);
            Label(a,"CROSS AISLE",25,47,.045f); Label(b,"RECEIVING",42,120,.045f);
            Tall(y,"Tall cargo 1",32,80); Tall(y,"Tall cargo 2",40,94);
            var forklift=Place(Movable+"Forklift.prefab","Parked forklift revised",y,14,0,77,90,true);
            Require(Visual(forklift).size.x<7 && Visual(forklift).size.z<7,"Unexpected forklift scale");
            Bay(y,"Forklift parking",14,77,8,8,yellow,-.015f); Label(y,"FORKLIFT PARKING",14,71,.015f);
            PalletLoad(y,"Yard staging pallet 1",17,94,1.1f); PalletLoad(y,"Yard staging pallet 2",20,94,1.1f);
            Bay(y,"Yard staging",18.5f,94,7,5,yellow,-.015f); Label(y,"STAGING",18.5f,90,.015f);
            Bay(y,"Pedestrian walkway",55,87,3,34,yellow,-.015f);
            for(int i=0;i<12;i++) Stripe(y,"Walkway stripe",55,71+i*2.8f,2.6f,.12f,blue,-.015f);
            Label(y,"WALKWAY",55,69.5f,.015f);
            var flight=c.course.GetComponent<HardcodedWarehouseFlight>(); if(flight) { Undo.RecordObject(flight,"Disable local flight"); flight.enabled=false; PrefabUtility.RecordPrefabInstancePropertyModifications(flight); }
            // Old camera script toggles global renderer.enabled, including sensor views. Keep roofs visible for all cameras.
            foreach(var view in Object.FindObjectsByType<WarehouseCourseViews>(FindObjectsInactive.Include,FindObjectsSortMode.None))
            {
                Undo.RecordObject(view,"Keep physical roofs sensor-visible");
                if(view.roofs!=null) foreach(var r in view.roofs) if(r) { Undo.RecordObject(r,"Restore roof renderer"); r.enabled=true; PrefabUtility.RecordPrefabInstancePropertyModifications(r); }
                view.roofs=Array.Empty<Renderer>(); PrefabUtility.RecordPrefabInstancePropertyModifications(view);
            }
            Physics.SyncTransforms(); EditorSceneManager.MarkSceneDirty(c.scene);
            Undo.CollapseUndoOperations(group); Validate();
            Debug.Log("M1/M2 layout applied UNSAVED. Review report, scene and Console before Ctrl+S. Ctrl+Z undoes the upgrade.");
        }
        catch(Exception e) { Undo.RevertAllDownToGroup(group); Physics.SyncTransforms(); Debug.LogError("Upgrade rolled back: "+e); }
    }
    static bool Ignore(Collider col,Context c) => col.transform.IsChildOf(c.course.drone.transform)||col.transform.IsChildOf(c.course.package.transform);
    static string Hits(IEnumerable<Collider> cols,Context c) => string.Join("; ",cols.Where(col=>col && !Ignore(col,c)).Select(col=>PathOf(col.transform)).Distinct());
    static float RayDistance(Vector3 start,Vector3 direction,Context c,float limit=40f)
    {
        return Physics.RaycastAll(start,direction,limit,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore)
            .Where(h=>!Ignore(h.collider,c)).Select(h=>h.distance).DefaultIfEmpty(limit).Min();
    }
    static void SampleClearances(Context c,StringBuilder b)
    {
        b.AppendLine("Sampled clearances (0.5m longitudinal steps, capped rays; not exact continuous collider-face minima):");
        for(int i=0;i<Route.Length-1;i++)
        {
            var d=Route[i+1]-Route[i]; var side=Vector3.Cross(Vector3.up,d.normalized);
            int n=Mathf.Max(1,Mathf.CeilToInt(d.magnitude/.5f)); float width=80, overhead=43;
            for(int k=0;k<=n;k++)
            {
                var p=Vector3.Lerp(Route[i],Route[i+1],k/(float)n);
                foreach(float y in new[]{1.50f,2.0f,2.5f,3f,3.5f,3.76f})
                {
                    var origin=new Vector3(p.x,y,p.z);
                    width=Mathf.Min(width,RayDistance(origin,side,c)+RayDistance(origin,-side,c));
                }
                foreach(float lateral in new[]{-1.55f,0f,1.55f})
                    overhead=Mathf.Min(overhead,p.y+RayDistance(p+side*lateral,Vector3.up,c));
            }
            b.AppendLine($"Segment {i+1}: sampled opposing-face width {width:F3}m; sampled overhead world Y {overhead:F3}m (open sky capped at 43m)");
        }
        foreach(var marker in new[]{c.exit,c.entrance})
        {
            float width=80,height=40.1f;
            foreach(float y in new[]{.25f,1f,2f,3f,4.25f})
            {
                var p=new Vector3(marker.position.x,y,marker.position.z);
                width=Mathf.Min(width,RayDistance(p,Vector3.left,c)+RayDistance(p,Vector3.right,c));
            }
            foreach(float x in new[]{-2.9f,-1.5f,0f,1.5f,2.9f})
            { var p=new Vector3(marker.position.x+x,.1f,marker.position.z); height=Mathf.Min(height,p.y+RayDistance(p,Vector3.up,c)); }
            b.AppendLine($"{marker.name}: sampled width {width:F3}m, sampled overhead world Y {height:F3}m (assuming floor Y=0; verify actual faces)");
        }
    }
    static void AppendValidation(Context c,StringBuilder b)
    {
        int fail=0; b.AppendLine("\nSTATIC CHECKS (candidate geometry only; no ROS or physical delivery claim)");
        b.AppendLine("Envelope 3.10 x 2.282 x 3.10 m, root y=3, world-axis-aligned; rotations and descent not certified.");
        for(int i=0;i<Route.Length;i++)
        {
            var at=Route[i]+Offset;
            var hits=Hits(Physics.OverlapBox(at,Half,Quaternion.identity,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore),c);
            if(hits.Length>0) { fail++; b.AppendLine($"FAIL envelope at {Route[i]}: {hits}"); }
            if(i==Route.Length-1) continue;
            var d=Route[i+1]-Route[i];
            hits=Hits(Physics.BoxCastAll(at,Half,d.normalized,Quaternion.identity,d.magnitude,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore).Select(h=>h.collider),c);
            if(hits.Length>0) { fail++; b.AppendLine($"FAIL envelope sweep {i+1}: {hits}"); } else b.AppendLine($"PASS envelope sweep {i+1}: {Route[i]} -> {Route[i+1]}");
            // Six metre corridor at carried flight height, excluding endpoint extension.
            var crossHalf=Mathf.Abs(d.x)>Mathf.Abs(d.z)?new Vector3(.03f,Half.y,2.995f):new Vector3(2.995f,Half.y,.03f);
            hits=Hits(Physics.BoxCastAll(at,crossHalf,d.normalized,Quaternion.identity,d.magnitude,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore).Select(h=>h.collider).Concat(Physics.OverlapBox(at,crossHalf,Quaternion.identity,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore)),c);
            if(hits.Length>0) { fail++; b.AppendLine($"FAIL 6m corridor {i+1}: {hits}"); } else b.AppendLine($"PASS 6m corridor {i+1}");
        }
        for(int i=1;i<Route.Length-1;i++)
        {
            if(Vector3.Dot((Route[i]-Route[i-1]).normalized,(Route[i+1]-Route[i]).normalized)>.99f) continue;
            var hits=Hits(Physics.OverlapBox(Route[i]+Offset,new Vector3(2.995f,Half.y,2.995f),Quaternion.identity,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore),c);
            if(hits.Length>0) { fail++; b.AppendLine($"FAIL 6x6 turn at {Route[i]}: {hits}"); } else b.AppendLine($"PASS 6x6 turn at {Route[i]}");
        }
        foreach(var marker in new[]{c.exit,c.entrance})
        {
            var center=marker.position; center.y=2.25f;
            // 1 cm inset to avoid numerical touching of the exact design boundary.
            var hits=Hits(Physics.OverlapBox(center,new Vector3(2.995f,2.24f,.16f),Quaternion.identity,Physics.DefaultRaycastLayers,QueryTriggerInteraction.Ignore),c);
            if(hits.Length>0) { fail++; b.AppendLine($"FAIL nominal 6 x 4.5 doorway {marker.name}: {hits}"); } else b.AppendLine($"PASS nominal 6 x 4.5 doorway {marker.name} (inset 0.01m, inspect actual faces)");
        }
        foreach(var root in new[]{c.a,c.b,c.yard})
        {
            var g=root.transform.Find(Generated); if(!g) continue;
            foreach(Transform t in g)
                if(t.name.StartsWith("Tall cargo")||t.name.Contains("rack")||t.name.Contains("forklift revised")) { var v=Visual(t.gameObject); b.AppendLine($"Measured renderer bounds {PathOf(t)} center={v.center:F3} size={v.size:F3}"); }
            foreach(var col in g.GetComponentsInChildren<Collider>()) if(col.enabled && !col.isTrigger && (Physics.DefaultRaycastLayers & (1<<col.gameObject.layer))==0) { fail++; b.AppendLine("FAIL excluded collider layer "+PathOf(col.transform)); }
        }
        SampleClearances(c,b);
        foreach(var root in c.scene.GetRootGameObjects()) foreach(var t in root.GetComponentsInChildren<Transform>(true))
            if(GameObjectUtility.GetMonoBehavioursWithMissingScriptCount(t.gameObject)>0) { fail++; b.AppendLine("FAIL missing script: "+PathOf(t)); }
        var local=c.course.GetComponent<HardcodedWarehouseFlight>();
        if(local && local.enabled) { fail++; b.AppendLine("FAIL hardcoded flight enabled"); }
        foreach(string name in new[]{"Pickup inside A","Delivery inside B"})
        {
            var pad=Marker(c.scene,name); var col=pad?pad.GetComponent<BoxCollider>():null;
            if(!col || !col.enabled || Mathf.Abs(col.bounds.size.x-5)>.02f || Mathf.Abs(col.bounds.size.z-5)>.02f) { fail++; b.AppendLine("FAIL missing or changed 5m pad: "+name); }
            else b.AppendLine("Pad "+name+" bounds="+col.bounds);
        }
        b.AppendLine("Static failures: "+fail+". A zero count is NOT acceptance. Measure actual gaps and overhead faces; check pickup/drop descent, yaw, sensor images, references, and physical ROS trials.");
        b.AppendLine("Old fixed-route tests are baseline fixtures. Dashboard exporter/schema absent in supplied branch; use team version after integration.");
    }
    [MenuItem(Menu+"3 Validate revised layout")]
    public static void Validate()
    {
        var c=GetContext(); Physics.SyncTransforms(); var b=new StringBuilder(); AppendValidation(c,b); Write(b.ToString()); Debug.Log(b.ToString());
    }
}
