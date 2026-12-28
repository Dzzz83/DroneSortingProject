using System;
using System.Linq;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>One-time, undoable scene authoring for milestone2 snapshot 4f18fec.</summary>
public static class ExtendedYardSetup
{
    const float Extension = 24f;
    public const float DestinationZ = 143.5f;
    const string SecondVisual = "Longitudinal forklift";
    public const string SecondCollider = "Longitudinal forklift collision";
    public const string FirstCollider = "Parked forklift collision";
    const string CargoName = "Cargo group C";
    static readonly Vector3 SecondStart = new Vector3(30.5f, 2.2321763f, 124f);
    static readonly Vector3 SecondTravel = new Vector3(12.5f, 0f, -4f);

    [MenuItem("Drone Delivery/Extend Yard and Add Second Forklift")]
    public static void Configure()
    {
        RequireScene();
        if (SceneManager.GetActiveScene().isDirty)
            throw new InvalidOperationException("Save or revert existing scene edits before applying the yard extension.");
        if (GameObject.Find(SecondCollider) || GameObject.Find(SecondVisual) || GameObject.Find(CargoName))
        {
            ValidateLayout();
            Debug.Log("Extended yard already configured; no changes made.");
            return;
        }
        Physics.SyncTransforms();
        var yard = Find("Static loading yard");
        var a = Find("Warehouse A");
        var b = Find("Warehouse B");
        var asphalt = Find("Yard asphalt");
        var entrance = Find("WarehouseBEntrance");
        var delivery = Find("DeliveryPoint");
        var deliveryMark = Find("Delivery inside B");
        var observation = Find("Delivery observation volume B");
        var first = Find(FirstCollider).GetComponent<DynamicForklift>();
        var cargoA = Find("Cargo group A");
        var cargoB = Find("Cargo group B");
        var views = UnityEngine.Object.FindFirstObjectByType<WarehouseCourseViews>();
        var course = UnityEngine.Object.FindFirstObjectByType<WarehouseCourse>();
        Require(first && first.visual && first.collisionBox && first.course == course && first.views == views,
            "existing forklift wiring");
        Require(first.enabled && first.mode == DynamicForklift.TrafficMode.Approach &&
            first.travel == new Vector3(4,0,0) && Near(first.reverseRange,14f) && first.stopAtEnd, "existing crossing settings");
        Require(course && views && course.deliveryVolume && course.deliveryVolume.transform == observation.transform,
            "delivery observation and camera wiring");
        Require(b.transform.parent == null && a.transform.parent == null &&
            entrance.transform.parent == null && delivery.transform.parent == null &&
            deliveryMark.transform.parent == null && observation.transform.parent == null &&
            asphalt.transform.parent == yard.transform && cargoA.transform.parent == yard.transform &&
            cargoB.transform.parent == yard.transform && first.transform.parent == yard.transform &&
            first.visual.parent == yard.transform, "reviewed root hierarchy");
        Require(Near(b.transform.position.z,174.5f) && Near(entrance.transform.position.z,107.4f) &&
            Near(delivery.transform.position.z,119.5f) && Near(deliveryMark.transform.position.z,119.5f) &&
            Near(observation.transform.position.z,119.5f) && Near(asphalt.transform.position.z,87.2f) &&
            Near(asphalt.transform.localScale.z,42f) && Near(Find("WarehouseAExit").transform.position.z,67.1f) &&
            Near(first.collisionBox.bounds.center.z,85f) && Near(first.collisionBox.bounds.center.x,43f) &&
            Near(cargoA.transform.position.z,76f) && Near(cargoB.transform.position.z,91f),
            "snapshot geometry; do not apply to an independently moved scene");
        Require(SolidColliders(cargoA).Length == 2, "two solid Cargo A proxies");
        Require(first.visual.GetComponentsInChildren<Collider>(true).All(c => !c.enabled || c.isTrigger),
            "forklift visual does not contain a competing solid collider");
        var laneSample = yard.transform.Cast<Transform>().FirstOrDefault(t => t.name == "Yard lane marking");
        Require(laneSample && SolidColliders(laneSample.gameObject).Length == 0, "decorative yard lane sample");

        Undo.IncrementCurrentGroup();
        int group = Undo.GetCurrentGroup();
        Undo.SetCurrentGroupName("Extend warehouse yard");
        try
        {
            // Move the whole building including its indoor props. Separate world-space
            // landmarks/ground markings/observation trigger must follow it exactly.
            foreach (var obj in new[] { b, entrance, delivery, deliveryMark, observation })
                Move(obj.transform, Vector3.forward * Extension);
            Move(asphalt.transform, Vector3.forward * (Extension / 2f));
            Undo.RecordObject(asphalt.transform, "Extend asphalt");
            asphalt.transform.localScale += Vector3.forward * Extension;
            PrefabUtility.RecordPrefabInstancePropertyModifications(asphalt.transform);

            // Extend the existing lane markings, leaving all existing yard objects alone.
            for (int z = 106; z <= 126; z += 4)
            {
                var mark = Clone(laneSample.gameObject, yard.transform, "Extended yard lane marking");
                mark.transform.position = new Vector3(laneSample.position.x, laneSample.position.y, z);
            }
            var cargo = Clone(cargoA, yard.transform, CargoName);
            cargo.transform.position = new Vector3(37f, cargoA.transform.position.y, 112f);
            // Two existing container models become ONE tall static stack.
            // Their source children are paired at local Z=-/+1.42. Keep the
            // original model-to-box offsets while aligning both footprints.
            Require(cargo.transform.childCount == 4, "two container proxies and two visual roots");
            foreach (Transform child in cargo.transform)
            {
                Vector3 position = child.localPosition;
                Require(Mathf.Abs(Mathf.Abs(position.z) - 1.42f) < .04f,
                    "Cargo A child differs from reviewed container offsets");
                bool upper = position.z > 0f;
                child.localPosition = position + new Vector3(0f, upper ? 2.59f : 0f, upper ? -1.42f : 1.42f);
            }
            var cargoBoxes = SolidColliders(cargo);
            Require(cargoBoxes.Length == 2, "Cargo C copied two solid proxies");
            foreach (var c in cargoBoxes)
                c.gameObject.name = c.transform.localPosition.y > 2f ? "Container C2 (upper)" : "Container C1 (lower)";

            // Rigid 90-degree yaw of both visual and proxy around the original
            // collision centre, retaining model-to-proxy alignment and scale.
            var yaw = Quaternion.Euler(0f, -90f, 0f);
            var visual = Clone(first.visual.gameObject, yard.transform, SecondVisual);
            visual.transform.SetPositionAndRotation(
                SecondStart + yaw * (first.visual.position - first.collisionBox.bounds.center),
                yaw * first.visual.rotation);
            foreach (var collider in visual.GetComponentsInChildren<Collider>(true))
                collider.enabled = false;
            var boxObject = new GameObject(SecondCollider);
            Undo.RegisterCreatedObjectUndo(boxObject, "Create longitudinal forklift proxy");
            Undo.SetTransformParent(boxObject.transform, yard.transform, "Parent forklift proxy");
            boxObject.layer = first.gameObject.layer;
            boxObject.transform.SetPositionAndRotation(
                SecondStart + yaw * (first.collisionBox.transform.position - first.collisionBox.bounds.center),
                yaw * first.collisionBox.transform.rotation);
            boxObject.transform.localScale = first.collisionBox.transform.localScale;
            var box = Undo.AddComponent<BoxCollider>(boxObject);
            box.center = first.collisionBox.center;
            box.size = first.collisionBox.size;
            box.sharedMaterial = first.collisionBox.sharedMaterial;
            ClearStatic(visual); ClearStatic(boxObject);
            var second = Undo.AddComponent<DynamicForklift>(boxObject);
            second.visual = visual.transform; second.collisionBox = box;
            second.course = course; second.views = views;
            second.mode = DynamicForklift.TrafficMode.Approach;
            second.travel = SecondTravel;
            second.forkliftSpeed = 2.7f;
            second.recheckSeconds = 3f;
            second.turnRadius = 4f;
            second.prediction.leadSeconds = 5.5f;
            second.prediction.initialSpeed = 2f;
            second.prediction.fallbackSeconds = 10f;
            second.prediction.advanceSeconds = .5f;
            second.prediction.fallbackRadius = 6f;
            second.prediction.approach = new[] {
                new Vector2(49.3f, 90), new Vector2(46.3f, 96.5f), new Vector2(48, 96.5f),
                new Vector2(48, 102.3f), new Vector2(47, 103.5f), new Vector2(41.5f, 120)
            };
            second.stopAtEnd = true;
            second.holdSeconds = 0f;
            EditorUtility.SetDirty(second);

            // Widen both spectator views, not drone-mounted sensors.
            Undo.RecordObject(views, "Frame extended yard");
            views.overviewTarget += Vector3.forward * 12;
            views.overviewPosition += new Vector3(6, 12, 3);
            views.yardTarget += Vector3.forward * 12;
            views.yardPosition += new Vector3(5, 12, 2);
            EditorUtility.SetDirty(views);

            ValidateGeometry(SecondStart);
            EditorSceneManager.MarkSceneDirty(yard.scene);
            Undo.CollapseUndoOperations(group);
            Selection.activeGameObject = boxObject;
            Debug.Log("EXTENDED_YARD_READY (UNSAVED): +24 m, Cargo C, longitudinal traffic. Inspect then save and export both dashboard maps.");
        }
        catch
        {
            Undo.RevertAllDownToGroup(group);
            Physics.SyncTransforms();
            throw;
        }
    }

    [MenuItem("Drone Delivery/Validate Extended Yard")]
    public static void ValidateLayout()
    {
        ValidateGeometry(new Vector3(30.5f, 2.2321763f, 93.4f));
        var walker = UnityEngine.Object.FindFirstObjectByType<DoorCrossing>();
        Require(walker && walker.entrance == Find("Yard worker crossing").transform &&
            Near(walker.transform.position.z, 74f) && Near(walker.entrance.position.z, 74.36f),
            "yard worker crossing");
        Require(Near(Find(FirstCollider).transform.position.z, 82f), "first forklift lane");
    }

    // The one-time extension tool checks its original layout before the yard is rearranged.
    static void ValidateGeometry(Vector3 expectedSecondStart)
    {
        RequireScene();
        Physics.SyncTransforms();
        var yard = Find("Static loading yard");
        var first = Find(FirstCollider).GetComponent<DynamicForklift>();
        var second = Find(SecondCollider).GetComponent<DynamicForklift>();
        var cargo = Find(CargoName);
        var course = UnityEngine.Object.FindFirstObjectByType<WarehouseCourse>();
        var views = UnityEngine.Object.FindFirstObjectByType<WarehouseCourseViews>();
        Require(first && second && first.visual && second.visual && first.collisionBox && second.collisionBox &&
            first.course == course && second.course == course && first.views == views && second.views == views &&
            first.enabled && second.enabled && first.mode == DynamicForklift.TrafficMode.Approach &&
            second.mode == DynamicForklift.TrafficMode.Approach, "independent traffic references");
        Require(first.gameObject == first.collisionBox.gameObject && second.gameObject == second.collisionBox.gameObject &&
            second.visual.gameObject.name == SecondVisual && second.transform.parent == yard.transform &&
            second.visual.parent == yard.transform && second.visual.GetComponentsInChildren<Collider>(true).All(c => !c.enabled),
            "separate velocity providers and visual proxies");
        Require(first.travel == new Vector3(4,0,0) && Near(first.reverseRange,14f) && first.stopAtEnd &&
            second.travel == SecondTravel && second.stopAtEnd && Near(first.forkliftSpeed,2.5f) &&
            Near(second.forkliftSpeed,2.7f) && Near(second.turnRadius,4f) &&
            Vector3.Distance(second.collisionBox.bounds.center, expectedSecondStart) < .03f &&
            second.collisionBox.enabled && !second.collisionBox.isTrigger && !second.gameObject.isStatic,
            "longitudinal movement settings and start");
        Require(Near(Find("Warehouse B").transform.position.z,198.5f) &&
            Near(Find("WarehouseBEntrance").transform.position.z,131.4f) &&
            Near(Find("Warehouse A").transform.position.z,0f) &&
            Near(Find("WarehouseAExit").transform.position.z,67.1f) &&
            Near(Find("DeliveryPoint").transform.position.z,DestinationZ) &&
            Near(Find("Delivery inside B").transform.position.z,DestinationZ) &&
            course && course.deliveryVolume && Near(course.deliveryVolume.transform.position.z,DestinationZ) &&
            Near(Find("Yard asphalt").transform.localScale.z,66f) &&
            Near(Find("Yard asphalt").transform.position.z,99.2f), "extended building, landmarks and floor");
        Require(cargo.transform.parent == yard.transform && Near(cargo.transform.position.x,37f) &&
            Near(cargo.transform.position.z,112f) && SolidColliders(cargo).Length == 2 &&
            cargo.GetComponentsInChildren<MonoBehaviour>(true).All(m => !(m is IObstacleVelocity)),
            "static cargo C");
        var stack = SolidColliders(cargo).OrderBy(c => c.bounds.center.y).ToArray();
        Require(Near(stack[0].bounds.min.y,0f) && Near(stack[0].bounds.max.y,2.59f) &&
            Near(stack[1].bounds.min.y,2.59f) && Near(stack[1].bounds.max.y,5.18f) &&
            Near(stack[0].bounds.center.x,stack[1].bounds.center.x) &&
            Near(stack[0].bounds.center.z,stack[1].bounds.center.z), "stacked cargo geometry");
        foreach (var c in stack) CheckSweep(c.bounds, Vector3.zero, cargo.transform, null);
        CheckSweep(first.collisionBox.bounds, Vector3.left * first.reverseRange, first.transform, first.visual);
        CheckSweep(first.collisionBox.bounds, first.travel, first.transform, first.visual);
        // A single axis-aligned box would include empty space inside the turn.
        var box = second.collisionBox;
        for (int i = 0; i <= 400; i++)
        {
            Vector3 center = box.bounds.center + second.Offset(second.Length * i / 400f, out var yaw);
            Vector3 half = box.size * .5f + new Vector3(.05f, -.025f, .05f);
            foreach (var hit in Physics.OverlapBox(center + Vector3.up * .025f, half,
                yaw * box.transform.rotation, Physics.AllLayers, QueryTriggerInteraction.Ignore))
                Require(hit == box || hit.transform.IsChildOf(second.visual), "turn intersects " + hit.name);
        }
        Debug.Log("EXTENDED_YARD_GEOMETRY_OK: new static cargo and both obstacle swept boxes clear of other solids.");
    }

    static void RequireScene()
    {
        Require(!EditorApplication.isPlayingOrWillChangePlaymode &&
            SceneManager.GetActiveScene().path == "Assets/Scenes/TwoWarehouseDelivery.unity",
            "open TwoWarehouseDelivery in Edit mode");
    }
    static GameObject Find(string name)
    {
        var obj = GameObject.Find(name);
        Require(obj, "missing " + name);
        return obj;
    }
    static void Require(bool value, string reason)
    {
        if (!value) throw new InvalidOperationException("Extended yard: " + reason);
    }
    static bool Near(float value, float expected) => Mathf.Abs(value - expected) < .03f;
    static Collider[] SolidColliders(GameObject obj) => obj.GetComponentsInChildren<Collider>()
        .Where(c => c.enabled && !c.isTrigger).ToArray();
    static void Move(Transform t, Vector3 delta)
    {
        Undo.RecordObject(t, "Move course geometry"); t.position += delta;
        PrefabUtility.RecordPrefabInstancePropertyModifications(t);
    }
    static GameObject Clone(GameObject original, Transform parent, string name)
    {
        var clone = UnityEngine.Object.Instantiate(original, parent);
        clone.name = name;
        Undo.RegisterCreatedObjectUndo(clone, "Clone " + name);
        return clone;
    }
    static void ClearStatic(GameObject obj)
    {
        foreach (var t in obj.GetComponentsInChildren<Transform>(true))
        {
            Undo.RecordObject(t.gameObject, "Clear moving static flags");
            GameObjectUtility.SetStaticEditorFlags(t.gameObject, 0);
            PrefabUtility.RecordPrefabInstancePropertyModifications(t.gameObject);
        }
    }
    static void CheckSweep(Bounds b, Vector3 travel, Transform ignoreA, Transform ignoreB)
    {
        // Conservative axis-aligned swept volume. Ignore only floor contact
        // in the bottom 5 cm; do not ignore other warehouse/yard obstacles.
        Vector3 half = b.extents + new Vector3(Mathf.Abs(travel.x)*.5f, -.025f, Mathf.Abs(travel.z)*.5f);
        foreach (var hit in Physics.OverlapBox(b.center + travel*.5f + Vector3.up*.025f, half,
            Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore))
        {
            if (hit.transform.IsChildOf(ignoreA) || (ignoreB && hit.transform.IsChildOf(ignoreB))) continue;
            throw new InvalidOperationException("Extended yard swept box intersects " + hit.name);
        }
    }
}
