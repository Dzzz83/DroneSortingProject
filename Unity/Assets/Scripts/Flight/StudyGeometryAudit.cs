using System;
using System.Collections.Generic;
using DroneDelivery;
using UnityEngine;

/// <summary>Known assembly geometry, not environmental free-space evidence.</summary>
public static class StudyGeometryAudit
{
    [Serializable] public sealed class Component
    {
        [NonSerialized] public Collider source;
        [NonSerialized] public Vector3 outermostHorizontalCorner;
        public string name, representation;
        public bool payload;
        public Vector3 minimum_unity_body, maximum_unity_body;
    }

    [Serializable] public sealed class Assembly
    {
        public string session;
        public int reset_sequence;
        public bool loaded;
        public Vector3 root_unity_world;
        public Quaternion rotation_unity_world;
        public float enclosing_radius_m;
        public Component[] components;
    }

    public static Assembly Capture(PackageHandling handling, bool warehouseHitboxes = false)
    {
        Physics.SyncTransforms();
        var physics = new StudyPhysicsSnapshot(handling);
        var parts = new List<Component>();
        AddColliders(physics, handling.GetComponentsInChildren<Collider>(), false, parts);
        if (handling.HasPackage)
            AddColliders(physics, handling.HeldPackage.GetComponentsInChildren<Collider>(), true, parts);
        if (parts.Count == 0) throw new InvalidOperationException("No physical assembly geometry.");
        if (warehouseHitboxes) parts = WarehouseHitboxes(handling, physics, parts);
        float radius = 0;
        foreach (var part in parts)
        {
            Vector3 farthest = Vector3.Max(Abs(part.minimum_unity_body), Abs(part.maximum_unity_body));
            radius = Mathf.Max(radius, farthest.magnitude);
        }
        var course = handling.GetComponent<WarehouseCourse>();
        return new Assembly {
            session = course.UnitySessionId, reset_sequence = course.ResetSequence, loaded = handling.HasPackage,
            root_unity_world = physics.Position, rotation_unity_world = physics.Rotation,
            enclosing_radius_m = radius, components = parts.ToArray()
        };
    }

    // Validate only this physical snapshot. Never export surrounding scene geometry.
    static List<Component> WarehouseHitboxes(PackageHandling handling, StudyPhysicsSnapshot physics,
        List<Component> parts)
    {
        var surround = handling.GetComponent<KinematicSurround>();
        var gripper = surround != null ? surround.Gripper :
            handling.GetComponent<PhysicsFlightController>().GripperContactRegion;
        if (gripper == null || !gripper.enabled || gripper.isTrigger)
            throw new InvalidOperationException("Missing warehouse gripper region.");
        var boxes = new List<Component>();
        foreach (var part in parts)
        {
            string role = part.payload ? "package" : part.source == gripper ? "gripper" : "aircraft";
            var box = boxes.Find(item => item.name == role);
            if (box == null)
            {
                box = new Component { name = role, payload = part.payload,
                    representation = "warehouse body hitbox",
                    minimum_unity_body = part.minimum_unity_body, maximum_unity_body = part.maximum_unity_body };
                boxes.Add(box);
            }
            box.minimum_unity_body = Vector3.Min(box.minimum_unity_body, part.minimum_unity_body);
            box.maximum_unity_body = Vector3.Max(box.maximum_unity_body, part.maximum_unity_body);
        }
        if (boxes.Count != (handling.HasPackage ? 3 : 2))
            throw new InvalidOperationException("Incomplete warehouse hitboxes.");
        foreach (var box in boxes)
        {
            Vector3 center = (box.minimum_unity_body + box.maximum_unity_body) * .5f;
            Vector3 half = (box.maximum_unity_body - box.minimum_unity_body) * .5f;
            foreach (var other in Physics.OverlapBox(physics.Position + physics.Rotation * center,
                half, physics.Rotation, Physics.AllLayers, QueryTriggerInteraction.Ignore))
            {
                if (other.transform.IsChildOf(handling.transform)) continue;
                if (handling.HasPackage && other.transform.IsChildOf(handling.HeldPackage.transform)
                    && box.name != "aircraft") continue;
                throw new InvalidOperationException($"Warehouse {box.name} overlaps {other.name}.");
            }
        }
        return boxes;
    }

    static Vector3 Abs(Vector3 vector) => new Vector3(Mathf.Abs(vector.x), Mathf.Abs(vector.y), Mathf.Abs(vector.z));

    static void AddColliders(StudyPhysicsSnapshot physics, Collider[] colliders, bool payload, List<Component> parts)
    {
        foreach (var collider in colliders)
        {
            if (!collider.enabled || collider.isTrigger || !collider.gameObject.activeInHierarchy) continue;
            var box = collider as BoxCollider;
            Bounds bounds = box != null ? new Bounds(box.center, box.size) : collider.bounds;
            Matrix4x4 localToWorld = physics.LocalToWorld(collider.transform);
            Vector3 minimum = Vector3.one * float.PositiveInfinity, maximum = Vector3.one * float.NegativeInfinity;
            Vector3 outermost = Vector3.zero;
            float maximumSquared = 0;
            for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
            for (int z = -1; z <= 1; z += 2)
            {
                Vector3 point = bounds.center + Vector3.Scale(bounds.extents, new Vector3(x, y, z));
                if (box != null) point = localToWorld.MultiplyPoint3x4(point);
                point = physics.ToBody(point);
                // Measure before taking the AABB: its X and Z extrema may be different corners.
                float squared = point.x * point.x + point.z * point.z;
                if (squared > maximumSquared)
                {
                    outermost = point;
                    maximumSquared = squared;
                }
                minimum = Vector3.Min(minimum, point);
                maximum = Vector3.Max(maximum, point);
            }
            parts.Add(new Component { source = collider, name = collider.name, payload = payload,
                outermostHorizontalCorner = outermost,
                representation = box != null ? "body AABB of box corners" : "body AABB of world collider bounds",
                minimum_unity_body = minimum, maximum_unity_body = maximum });
        }
    }

    public static float SurveyYawBay(PackageHandling handling, Assembly assembly)
    {
        const float reserve = .5f;
        Physics.SyncTransforms();
        foreach (var collider in Physics.OverlapSphere(handling.transform.position, assembly.enclosing_radius_m + reserve,
            Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
        {
            if (collider.transform.IsChildOf(handling.transform) ||
                (handling.HasPackage && collider.transform.IsChildOf(handling.HeldPackage.transform))) continue;
            throw new InvalidOperationException("Diagnostic yaw bay intersects " + collider.name);
        }
        return reserve;
    }

    public static void SurveyResponseCorridor(PackageHandling handling, Assembly assembly, Vector3 end)
    {
        Physics.SyncTransforms();
        foreach (var collider in Physics.OverlapCapsule(handling.transform.position, end,
            assembly.enclosing_radius_m + .5f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
        {
            if (collider.transform.IsChildOf(handling.transform) ||
                (handling.HasPackage && collider.transform.IsChildOf(handling.HeldPackage.transform))) continue;
            throw new InvalidOperationException("Response corridor intersects " + collider.name);
        }
    }
}
