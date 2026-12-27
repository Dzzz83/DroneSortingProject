using System;
using System.Collections;
using System.Collections.Generic;
using DroneDelivery;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Shared local collider occupancy, never route selection. ROS world Z is up.</summary>
public sealed class LocalOccupancyPublisher : MonoBehaviour
{
    public const string Topic = "/drone/occupancy";
    const float Resolution = .25f;
    readonly LocalVoxelCapture sensor = new LocalVoxelCapture();
    int side = 48;
    WarehouseCourse course;
    PackageHandling handling;
    ROSConnection ros;
    double nextCapture;
    int sequence;
    bool ready;
    Quaternion heading;
    Box[] cachedGeometry;
    bool geometryLoaded;

    [Serializable]
    public class Box { public float[] bounds; }
    [Serializable]
    public class Snapshot
    {
        public string frame = "warehouse", session, states, velocity_indices;
        public int version = 2;
        public LocalVoxelCapture.Velocity[] velocities;
        public int sequence, reset_sequence;
        public double stamp, capture_ms;
        public float resolution = Resolution;
        public int[] origin, shape = {48,48,24};
        public bool loaded;
        public Box[] geometry;
    }

    IEnumerator Start()
    {
        string configuredSide = Environment.GetEnvironmentVariable("DRONE_OCCUPANCY_SIDE");
        if (configuredSide != null && (!int.TryParse(configuredSide, out side) ||
            (side != 32 && side != 48 && side != 64)))
            throw new InvalidOperationException("DRONE_OCCUPANCY_SIDE must be 32, 48 or 64.");
        course = GetComponent<WarehouseCourse>();
        handling = GetComponent<PackageHandling>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<StringMsg>(Topic, queue_size: 1);
        heading = transform.rotation;
        yield return null; // Course setup and shared collision geometry first.
        if (Environment.GetEnvironmentVariable("DRONE_LOADED_TRIAL") != "0")
        {
            // Fixture-only attachment before measurement; never a navigation command.
            handling.gripper.Close();
            yield return new WaitUntil(() => handling.gripper.AtTarget);
            course.package.transform.SetPositionAndRotation(handling.packageMount.position, handling.packageMount.rotation);
            Physics.SyncTransforms();
            if (!handling.TryCompleteGrasp(course.package))
                throw new InvalidOperationException("Loaded trial fixture could not attach package.");
        }
        Physics.SyncTransforms();
        ready = true;
    }

    public Box[] Geometry()
    {
        if (cachedGeometry != null && geometryLoaded == handling.HasPackage) return cachedGeometry;
        geometryLoaded = handling.HasPackage;
        var boxes = new List<Box>();
        foreach (var collider in handling.GetComponentsInChildren<BoxCollider>())
        {
            if (!collider.enabled || collider.isTrigger) continue;
            Bounds b = collider.bounds;
            Vector3 lo = DroneRosFrames.ToRosWorld(b.min-transform.position);
            Vector3 hi = DroneRosFrames.ToRosWorld(b.max-transform.position);
            boxes.Add(new Box { bounds = new[] {lo.x,lo.y,lo.z,hi.x,hi.y,hi.z} });
        }
        cachedGeometry = boxes.ToArray();
        return cachedGeometry;
    }

    public Snapshot Capture()
    {
        if (!ready || transform.rotation != heading) throw new InvalidOperationException("Invalid fixed-heading setup.");
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Physics.SyncTransforms();
        double stamp = DroneTelemetryPublisher.UtcSeconds();
        LocalVoxelCapture.Grid grid = sensor.Capture(transform.position, transform, side);
        var snapshot = new Snapshot { session=course.UnitySessionId, reset_sequence=course.ResetSequence,
            sequence=sequence++, stamp=stamp, origin=grid.origin, shape=grid.shape, loaded=handling.HasPackage,
            geometry=Geometry(), states=Convert.ToBase64String(grid.states),
            velocity_indices=LocalVoxelCapture.EncodeIndices(grid.velocityIndices), velocities=grid.velocities };
        snapshot.capture_ms = watch.Elapsed.TotalMilliseconds;
        return snapshot;
    }

    public bool CellOccupied(Vector3 center) => sensor.CellOccupied(center, transform);

    /// <summary>Run after scripted obstacle Updates so position and velocity describe one instant.</summary>
    void LateUpdate()
    {
        if (!ready || ros == null || !ros.HasConnectionThread || ros.HasConnectionError) return;
        if (Time.realtimeSinceStartupAsDouble < nextCapture) return;
        nextCapture=Time.realtimeSinceStartupAsDouble+.1;
        ros.Publish(Topic,new StringMsg(JsonUtility.ToJson(Capture())));
    }
}
