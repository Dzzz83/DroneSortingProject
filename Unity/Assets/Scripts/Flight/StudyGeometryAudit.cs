using System;
using System.Collections.Generic;
using DroneDelivery;
using UnityEngine;

/// <summary>Known assembly geometry, not environmental free-space evidence.</summary>
public static class StudyGeometryAudit
{
    [Serializable] public sealed class Component
    {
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

    public static Assembly Capture(PackageHandling handling)
    {
        var parts = new List<Component>();
        AddColliders(handling.transform, handling.GetComponentsInChildren<Collider>(), false, parts);
        if (handling.HasPackage)
            AddColliders(handling.transform, handling.HeldPackage.GetComponentsInChildren<Collider>(), true, parts);
        if (parts.Count == 0) throw new InvalidOperationException("No physical assembly geometry.");
        float radius = 0;
        foreach (var part in parts)
        {
            Vector3 farthest = Vector3.Max(Abs(part.minimum_unity_body), Abs(part.maximum_unity_body));
            radius = Mathf.Max(radius, farthest.magnitude);
        }
        var course = handling.GetComponent<WarehouseCourse>();
        return new Assembly {
            session = course.UnitySessionId, reset_sequence = course.ResetSequence, loaded = handling.HasPackage,
            root_unity_world = handling.transform.position, rotation_unity_world = handling.transform.rotation,
            enclosing_radius_m = radius, components = parts.ToArray()
        };
    }

    static Vector3 Abs(Vector3 vector) => new Vector3(Mathf.Abs(vector.x), Mathf.Abs(vector.y), Mathf.Abs(vector.z));

    static void AddColliders(Transform root, Collider[] colliders, bool payload, List<Component> parts)
    {
        foreach (var collider in colliders)
        {
            if (!collider.enabled || collider.isTrigger || !collider.gameObject.activeInHierarchy) continue;
            var box = collider as BoxCollider;
            Bounds bounds = box != null ? new Bounds(box.center, box.size) : collider.bounds;
            Vector3 minimum = Vector3.one * float.PositiveInfinity, maximum = Vector3.one * float.NegativeInfinity;
            for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
            for (int z = -1; z <= 1; z += 2)
            {
                Vector3 point = bounds.center + Vector3.Scale(bounds.extents, new Vector3(x, y, z));
                if (box != null) point = box.transform.TransformPoint(point);
                point = root.InverseTransformPoint(point);
                minimum = Vector3.Min(minimum, point);
                maximum = Vector3.Max(maximum, point);
            }
            parts.Add(new Component { name = collider.name, payload = payload,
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
