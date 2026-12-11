using System;
using DroneDelivery;
using UnityEditor;
using UnityEngine;

/// <summary>Read-only editor audit of the actual in-scene drone envelope.</summary>
public static class DepthEnvelopeAudit
{
    // Samples only geometry, never supplies free-space evidence to navigation.
    public static Bounds FlightAttitudeEnvelope(GameObject drone, GameObject payload = null)
    {
        var points = new System.Collections.Generic.List<Vector3>();
        var boxes = new System.Collections.Generic.List<BoxCollider>(drone.GetComponentsInChildren<BoxCollider>());
        if (payload != null) boxes.AddRange(payload.GetComponentsInChildren<BoxCollider>());
        foreach (var box in boxes)
        {
            if (!box.enabled || box.isTrigger) continue;
            for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
            for (int z = -1; z <= 1; z += 2)
                points.Add(drone.transform.InverseTransformPoint(box.transform.TransformPoint(box.center +
                    Vector3.Scale(box.size * .5f, new Vector3(x, y, z)))));
        }
        Bounds envelope = new Bounds(Vector3.zero, Vector3.zero);
        foreach (float pitch in new[] { -15f, 0, 15f })
        foreach (float roll in new[] { -15f, 0, 15f })
        {
            if (Mathf.Abs(pitch) + Mathf.Abs(roll) > 15) continue;
            for (int yaw = 0; yaw < 360; yaw += 15)
                foreach (var point in points) envelope.Encapsulate(Quaternion.Euler(pitch, yaw, roll) * point);
        }
        return envelope;
    }

    [MenuItem("Drone Delivery/Report Depth Planner Envelope")]
    public static void Report()
    {
        if (!EditorApplication.isPlaying)
        {
            Debug.LogWarning("Enter Play before measuring the runtime drone envelope.");
            return;
        }
        var drone = UnityEngine.Object.FindAnyObjectByType<PackageHandling>();
        if (drone == null) throw new InvalidOperationException("No drone PackageHandling found.");
        Physics.SyncTransforms();
        Vector3 root = drone.transform.position;
        bool found = false;
        Bounds bounds = new Bounds(root, Vector3.zero);
        int colliders = 0;
        int renderers = 0;
        foreach (var component in drone.GetComponentsInChildren<Collider>(true))
        {
            if (!component.enabled || !component.gameObject.activeInHierarchy) continue;
            if (!found) { bounds = component.bounds; found = true; }
            else bounds.Encapsulate(component.bounds);
            colliders++;
        }
        foreach (var component in drone.GetComponentsInChildren<Renderer>(true))
        {
            if (!component.enabled || !component.gameObject.activeInHierarchy) continue;
            if (!found) { bounds = component.bounds; found = true; }
            else bounds.Encapsulate(component.bounds);
            renderers++;
        }
        if (!found) throw new InvalidOperationException("No enabled runtime geometry found.");
        float halfX = Mathf.Max(Mathf.Abs(bounds.min.x - root.x), Mathf.Abs(bounds.max.x - root.x));
        float halfY = Mathf.Max(Mathf.Abs(bounds.min.z - root.z), Mathf.Abs(bounds.max.z - root.z));
        float below = Mathf.Max(0f, root.y - bounds.min.y);
        float above = Mathf.Max(0f, bounds.max.y - root.y);
        Debug.Log($"DEPTH_ENVELOPE_AUDIT counts={colliders} colliders, {renderers} renderers " +
            $"package_attached={drone.HasPackage} " +
            $"ROS raw [half_x, half_y, below, above] = [{halfX:F3}, {halfY:F3}, {below:F3}, {above:F3}] m. " +
            "This is a bounding measurement, NOT a certified flight-clearance setting. " +
            "Add a justified margin to each dimension before enabling depth motion.");
        if (drone.HasPackage)
        {
            Bounds solid = drone.HeldPackage.GetComponent<BoxCollider>().bounds;
            Vector3 min = solid.min-root, max = solid.max-root;
            Debug.Log($"CARRIED_PACKAGE_BOX ROS [min_x,max_x,min_y,max_y,min_z,max_z] = " +
                $"[{min.x:F3},{max.x:F3},{min.z:F3},{max.z:F3},{min.y:F3},{max.y:F3}] m.");
        }
    }
}
