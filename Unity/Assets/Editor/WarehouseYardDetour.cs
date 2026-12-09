using System;
using System.Collections.Generic;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

// Scene-specific, one-time layout edit for PR #12. No ROS or mission changes.
public static class WarehouseYardDetour
{
    private const string ScenePath = "Assets/Scenes/TwoWarehouseDelivery.unity";
    private sealed class Move
    {
        public string Label;
        public string[] Names;
        public Vector2 OldCenter, OldSize, Delta;
        public Transform[] Objects;
        public Move(string label, string[] names, Vector2 center, Vector2 size, Vector2 delta)
        { Label = label; Names = names; OldCenter = center; OldSize = size; Delta = delta; }
    }

    [MenuItem("Drone Delivery/Adjust Yard to S Detour (unsaved)")]
    public static void Apply()
    {
        var scene = SceneManager.GetActiveScene();
        if (EditorApplication.isPlayingOrWillChangePlaymode || scene.path != ScenePath || scene.isDirty)
        { Debug.LogError("Open and save TwoWarehouseDelivery in Edit Mode before applying."); return; }
        var yards = scene.GetRootGameObjects().Where(g => g.name == "Static loading yard").ToArray();
        if (yards.Length != 1) { Debug.LogError("Expected one Static loading yard root."); return; }
        Transform yard = yards[0].transform;
        var moves = new[] {
            new Move("Cargo group A", new[]{"Cargo group A"}, new Vector2(20,72), new Vector2(6.13f,5.28f), new Vector2(12,8)),
            new Move("Cargo group B", new[]{"Cargo group B"}, new Vector2(47,104), new Vector2(6.13f,5.28f), new Vector2(-7,-10)),
            new Move("Parked forklift", new[]{"Parked forklift","Parked forklift collision"}, new Vector2(34,80), new Vector2(9.072f,5.518f), new Vector2(-20,-3)),
            new Move("Pallet cluster", new[]{"Palletised cargo","Palletised cargo collision","Static pallet stack","Static pallet stack collision"}, new Vector2(23.8f,96), new Vector2(2.569f,2.122f), new Vector2(-8.8f,3)),
            new Move("Tall box stack", new[]{"Tall box stack","Box stack seam"}, new Vector2(34,97), new Vector2(5,3), new Vector2(-14.5f,2))
        };
        Physics.SyncTransforms();
        foreach (var m in moves)
        {
            m.Objects = yard.Cast<Transform>().Where(t => m.Names.Contains(t.name)).ToArray();
            if (m.Names.Where(n => n != "Box stack seam").Any(n => !m.Objects.Any(t => t.name == n)))
            { Debug.LogError("Yard differs from expected PR #12 objects: " + m.Label + ". No edits made."); return; }
            if (!TryBounds(m.Objects, out Bounds b) ||
                Vector2.Distance(new Vector2(b.center.x,b.center.z), m.OldCenter) > .20f ||
                Vector2.Distance(new Vector2(b.size.x,b.size.z), m.OldSize) > .20f)
            { Debug.LogError("Unexpected collider footprint for " + m.Label + ": " + b + ". No edits made (possibly already moved)."); return; }
        }
        if (!EditorUtility.DisplayDialog("S-detour yard layout", "Move five existing obstacle groups with their visual and collision objects. No scene is saved. Continue?", "Apply", "Cancel")) return;
        Undo.IncrementCurrentGroup();
        int group = Undo.GetCurrentGroup();
        Undo.SetCurrentGroupName("Adjust yard to S detour");
        try
        {
            foreach (var m in moves)
            foreach (var t in m.Objects)
            {
                Undo.RecordObject(t, "Move " + m.Label);
                t.position += new Vector3(m.Delta.x,0,m.Delta.y);
                PrefabUtility.RecordPrefabInstancePropertyModifications(t);
            }
            Physics.SyncTransforms();
            // Check only yard solid colliders at the loaded planning height. The path is a test fixture, not a flight command.
            Vector2[] p = {new Vector2(34,67.1f), new Vector2(34,72), new Vector2(43,72), new Vector2(43,87), new Vector2(27,87), new Vector2(27,101), new Vector2(34,101), new Vector2(34,107.4f)};
            int failures = 0;
            for (int i=0; i<p.Length-1; ++i)
            {
                Vector2 lo=Vector2.Min(p[i],p[i+1]), hi=Vector2.Max(p[i],p[i+1]);
                Vector2 mid=(lo+hi)*.5f, half=(hi-lo)*.5f+new Vector2(3,3);
                var hits=Physics.OverlapBox(new Vector3(mid.x,2.631f,mid.y), new Vector3(half.x,1.141f,half.y), Quaternion.identity, ~0, QueryTriggerInteraction.Ignore)
                    .Where(c => c.transform.IsChildOf(yard) && c.enabled && c.gameObject.activeInHierarchy).ToArray();
                if (hits.Length>0) { failures++; Debug.LogWarning("Yard strip " + (i+1) + ": " + string.Join(", ",hits.Select(c=>c.name).Distinct())); }
            }
            if (failures>0) throw new InvalidOperationException(failures + " yard strip(s) blocked. Changes will be undone.");
            Undo.CollapseUndoOperations(group);
            EditorSceneManager.MarkSceneDirty(scene);
            Debug.Log("S-detour yard applied UNSAVED. 7/7 axis-aligned yard clearance strips passed at the 1.49–3.772 m planning band. Inspect visuals; doorway, yaw, descent, ROS and live runs still pending. Ctrl+Z undoes the move.");
        }
        catch (Exception e)
        {
            Undo.RevertAllDownToGroup(group);
            Physics.SyncTransforms();
            Debug.LogError("Yard adjustment rolled back: " + e.Message);
        }
    }

    private static bool TryBounds(Transform[] objects, out Bounds b)
    {
        b = new Bounds(); bool any=false;
        foreach (var t in objects)
        foreach (var c in t.GetComponentsInChildren<Collider>(false))
        {
            if (!c.enabled || c.isTrigger || !c.gameObject.activeInHierarchy) continue;
            if (!any) { b=c.bounds; any=true; } else b.Encapsulate(c.bounds);
        }
        return any;
    }
}
