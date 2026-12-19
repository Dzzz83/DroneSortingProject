using System;
using DroneDelivery;
using UnityEngine;

/// <summary>Fixed-heading vehicle collision geometry, independent of flight dynamics.</summary>
public static class VehicleGeometry
{
    public static void AddRotorRegions(Transform root)
    {
        foreach (Vector3 position in new[] { new Vector3(-.91f,.23f,.91f), new Vector3(.91f,.23f,.91f), new Vector3(.91f,.23f,-.91f), new Vector3(-.91f,.23f,-.91f) })
        {
            var region = new GameObject("Rotor swept region");
            region.transform.SetParent(root, false);
            region.transform.localPosition = position;
            var box = region.AddComponent<BoxCollider>();
            box.size = new Vector3(.84f, .06f, .84f);
        }
    }

    public static BoxCollider AddFittingRegions(Transform root, PackageHandling handling)
    {
        // The legacy plate/leg colliders omit these visible solids. Keep the
        // extra geometry profile-local instead of altering legacy scene assets.
        var fittings = new System.Collections.Generic.HashSet<string> {
            "Battery enclosure", "Battery latch", "GPS puck", "GPS mast", "Radio antenna",
            "Forward sensor", "Landing rail", "Skid rubber foot" };
        foreach (var mesh in root.GetComponentsInChildren<MeshFilter>())
        {
            if (!fittings.Contains(mesh.name) || mesh.GetComponent<Collider>() != null) continue;
            var box = mesh.gameObject.AddComponent<BoxCollider>();
            box.center = mesh.sharedMesh.bounds.center;
            box.size = mesh.sharedMesh.bounds.size;
        }
        if (handling != null && handling.gripper != null)
        {
            // One conservative proxy encloses the full saved open-jaw assembly.
            // Gripper articulation is visual; the captured package is parented to its mount.
            Bounds bounds = new Bounds(root.InverseTransformPoint(handling.gripper.transform.position), Vector3.zero);
            foreach (var mesh in handling.gripper.GetComponentsInChildren<MeshFilter>())
            {
                Bounds local = mesh.sharedMesh.bounds;
                for (int x = -1; x <= 1; x += 2)
                for (int y = -1; y <= 1; y += 2)
                for (int z = -1; z <= 1; z += 2)
                    bounds.Encapsulate(root.InverseTransformPoint(mesh.transform.TransformPoint(local.center +
                        Vector3.Scale(local.extents, new Vector3(x, y, z)))));
            }
            var proxy = new GameObject("Gripper capture region");
            proxy.transform.SetParent(root, false);
            proxy.transform.localPosition = bounds.center;
            var contactRegion = proxy.AddComponent<BoxCollider>();
            contactRegion.size = bounds.size;
            return contactRegion;
        }
        return null;
    }

}
