using System;
using System.Collections.Generic;
using DroneDelivery;
using UnityEngine;

/// <summary>A synchronous study range query uses physics poses, never interpolated visual poses.</summary>
public sealed class StudyPhysicsSnapshot
{
    readonly Dictionary<Rigidbody, Matrix4x4> bodyToWorld = new Dictionary<Rigidbody, Matrix4x4>();
    public Vector3 Position { get; }
    public Quaternion Rotation { get; }

    public StudyPhysicsSnapshot(PackageHandling handling)
    {
        var aircraft = handling.GetComponent<Rigidbody>();
        if (aircraft == null) throw new InvalidOperationException("Study range capture requires an aircraft Rigidbody.");
        Position = aircraft.position;
        Rotation = aircraft.rotation;
        AddBody(aircraft);
        if (handling.HasPackage)
        {
            var payload = handling.HeldPackage.GetComponent<Rigidbody>();
            if (payload == null) throw new InvalidOperationException("Study payload requires its own Rigidbody.");
            AddBody(payload);
        }
    }

    void AddBody(Rigidbody body)
    {
        // The physics study supports rigid, unit-scale roots; child geometry may be scaled.
        // A separate payload gets its own correction rather than the aircraft's correction.
        if ((body.transform.lossyScale - Vector3.one).sqrMagnitude > .000001f ||
            body.GetComponentsInChildren<Rigidbody>().Length != 1)
            throw new InvalidOperationException("Study physics geometry requires unit-scale roots without nested bodies: " + body.name);
        bodyToWorld.Add(body, Matrix4x4.TRS(body.position, body.rotation, Vector3.one));
    }

    public Matrix4x4 LocalToWorld(Transform geometry)
    {
        var owner = geometry.GetComponentInParent<Rigidbody>();
        if (owner == null || !bodyToWorld.TryGetValue(owner, out var physicalRoot))
            throw new InvalidOperationException("Unsupported study geometry Rigidbody owner: " + geometry.name);
        // Accumulate rigid mount/geometry transforms locally. Avoid subtracting
        // large visual world coordinates or transforming expanded world bounds.
        var local = Matrix4x4.identity;
        for (var part = geometry; part != owner.transform; part = part.parent)
            local = Matrix4x4.TRS(part.localPosition, part.localRotation, part.localScale) * local;
        return physicalRoot * local;
    }

    public Vector3 ToBody(Vector3 world) => Quaternion.Inverse(Rotation) * (world - Position);

    public DroneCameraPublisher.SelfGeometry CaptureSelfGeometry(PackageHandling handling,
        RosMessageTypes.BuiltinInterfaces.TimeMsg stamp)
    {
        var renderers = new List<Renderer>(handling.GetComponentsInChildren<Renderer>());
        if (handling.HasPackage && !handling.HeldPackage.transform.IsChildOf(handling.transform))
            renderers.AddRange(handling.HeldPackage.GetComponentsInChildren<Renderer>());
        var minimum = new List<Vector3>();
        var maximum = new List<Vector3>();
        foreach (var renderer in renderers)
        {
            if (!renderer.enabled || !renderer.gameObject.activeInHierarchy) continue;
            Bounds bounds = WorldBounds(renderer.localBounds, LocalToWorld(renderer.transform));
            minimum.Add(DroneRosFrames.ToRosWorld(bounds.min));
            maximum.Add(DroneRosFrames.ToRosWorld(bounds.max));
        }
        var course = handling.GetComponent<WarehouseCourse>();
        return new DroneCameraPublisher.SelfGeometry {
            session = course.UnitySessionId, reset_sequence = course.ResetSequence,
            seconds = stamp.sec, nanoseconds = stamp.nanosec,
            self_min = minimum.ToArray(), self_max = maximum.ToArray()
        };
    }

    public static Bounds WorldBounds(Bounds localBounds, Matrix4x4 localToWorld)
    {
        var result = new Bounds(localToWorld.MultiplyPoint3x4(localBounds.center), Vector3.zero);
        for (int x = -1; x <= 1; x += 2)
        for (int y = -1; y <= 1; y += 2)
        for (int z = -1; z <= 1; z += 2)
            result.Encapsulate(localToWorld.MultiplyPoint3x4(localBounds.center +
                Vector3.Scale(localBounds.extents, new Vector3(x, y, z))));
        return result;
    }
}
