using System;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

public static class DynamicForkliftSetup
{
    [MenuItem("Drone Delivery/Configure Dynamic Forklift")]
    static void Configure()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode || SceneManager.GetActiveScene().name != "TwoWarehouseDelivery")
            throw new InvalidOperationException("Open TwoWarehouseDelivery in Edit mode first.");
        var yard = GameObject.Find("Static loading yard");
        var visual = GameObject.Find("Parked forklift");
        var boxObject = GameObject.Find("Parked forklift collision");
        var cargo = GameObject.Find("Cargo group B");
        var course = UnityEngine.Object.FindFirstObjectByType<WarehouseCourse>();
        var views = UnityEngine.Object.FindFirstObjectByType<WarehouseCourseViews>();
        if (!yard || !visual || !boxObject || !cargo || !course || !views || !boxObject.TryGetComponent<BoxCollider>(out var box))
            throw new InvalidOperationException("Expected milestone2 objects not found.");
        if (!visual.transform.IsChildOf(yard.transform) || !boxObject.transform.IsChildOf(yard.transform) || !cargo.transform.IsChildOf(yard.transform))
            throw new InvalidOperationException("Unexpected yard hierarchy.");
        Vector3 travel = new Vector3(4f,0f,0f);
        Undo.IncrementCurrentGroup();
        int group = Undo.GetCurrentGroup();
        Undo.SetCurrentGroupName("Configure extended dynamic forklift");
        try
        {
            // Absolute world Z targets based on exported collider centers; repeat-safe.
            Physics.SyncTransforms();
            var cargoBoxes = cargo.GetComponentsInChildren<BoxCollider>();
            if (cargoBoxes.Length != 2) throw new InvalidOperationException("Expected two Cargo B container colliders.");
            Bounds cb = cargoBoxes[0].bounds; cb.Encapsulate(cargoBoxes[1].bounds);
            if (Mathf.Abs(cb.center.x - 31f) > .1f || Mathf.Min(Mathf.Abs(cb.center.z-87f), Mathf.Abs(cb.center.z-91f)) > .1f ||
                Mathf.Abs(box.bounds.center.x-43f) > .1f || Mathf.Min(Mathf.Abs(box.bounds.center.z-87f), Mathf.Abs(box.bounds.center.z-85f)) > .1f)
                throw new InvalidOperationException("Yard differs from reviewed snapshot. No changes applied.");
            Move(cargo.transform, Vector3.forward * (91f-cb.center.z));
            Vector3 shift = Vector3.forward * (85f-box.bounds.center.z);
            Move(visual.transform, shift); Move(boxObject.transform, shift);
            Physics.SyncTransforms();
            foreach (var c in cargoBoxes) Check(c.bounds, Vector3.zero, cargo.transform, null);
            Check(box.bounds, Vector3.left * 14f, visual.transform, boxObject.transform);
            Check(box.bounds, travel, visual.transform, boxObject.transform);
            foreach (var root in new[] { visual, boxObject })
                foreach (var t in root.GetComponentsInChildren<Transform>(true))
                {
                    Undo.RecordObject(t.gameObject, "Clear forklift static flags");
                    GameObjectUtility.SetStaticEditorFlags(t.gameObject, 0);
                    PrefabUtility.RecordPrefabInstancePropertyModifications(t.gameObject);
                }
            var oldTraffic = yard.GetComponent<DynamicForklift>();
            if (oldTraffic) Undo.DestroyObjectImmediate(oldTraffic);
            var traffic = boxObject.GetComponent<DynamicForklift>();
            if (!traffic) traffic = Undo.AddComponent<DynamicForklift>(boxObject);
            Undo.RecordObject(traffic, "Configure traffic");
            traffic.visual = visual.transform; traffic.collisionBox = box; traffic.course = course; traffic.views = views;
            traffic.travel = travel; traffic.forkliftSpeed = 2.5f;
            traffic.turnRadius = 0f; traffic.reverseRange = 14f;
            traffic.prediction.leadSeconds = 8f;
            traffic.prediction.approach = new[] { new Vector2(30,80.5f), new Vector2(49.3f,80.5f), new Vector2(49.3f,85) }; traffic.holdSeconds = 5f;
            traffic.mode = DynamicForklift.TrafficMode.Approach;
            traffic.stopAtEnd = true;
            traffic.prediction.advanceSeconds = 1.5f;
            EditorUtility.SetDirty(traffic);
            EditorSceneManager.MarkSceneDirty(yard.scene);
            Undo.CollapseUndoOperations(group);
            Selection.activeGameObject = boxObject;
            Debug.Log("Extended dynamic forklift configured UNSAVED: Cargo B Z=91, forklift Z=85, travel=+4/-14m. Inspect and save. Live avoidance not tested.");
        }
        catch { Undo.RevertAllDownToGroup(group); Physics.SyncTransforms(); throw; }
    }
    static void Move(Transform t, Vector3 delta)
    {
        Undo.RecordObject(t, "Move yard obstacle"); t.position += delta;
        PrefabUtility.RecordPrefabInstancePropertyModifications(t);
    }
    static void Check(Bounds b, Vector3 travel, Transform ignoreA, Transform ignoreB)
    {
        // Trim 5 cm at bottom to ignore floor contact.
        foreach (var hit in Physics.OverlapBox(b.center + travel*.5f + Vector3.up*.025f,
            b.extents + new Vector3(Mathf.Abs(travel.x)*.5f, -.025f, Mathf.Abs(travel.z)*.5f), Quaternion.identity,
            Physics.AllLayers, QueryTriggerInteraction.Ignore))
        {
            if (hit.transform.IsChildOf(ignoreA) || (ignoreB && hit.transform.IsChildOf(ignoreB))) continue;
            throw new InvalidOperationException("Yard clearance blocked by: " + hit.name + ". Changes rolled back.");
        }
    }
}
