using System;
using System.Collections;
using System.Collections.Generic;
using DroneDelivery;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>Ideal local collider occupancy, never route selection. ROS world Z is up.</summary>
public sealed class LocalOccupancyPublisher : MonoBehaviour
{
    public const string Topic = "/drone/occupancy";
    const float Resolution = .25f;
    readonly Collider[] overlaps = new Collider[128];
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
        public string frame = "warehouse", session, states;
        public int sequence, reset_sequence;
        public double stamp;
        public float resolution = Resolution;
        public int[] origin, shape = {32,32,24};
        public bool loaded;
        public Box[] geometry;
    }

    IEnumerator Start()
    {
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
        Physics.SyncTransforms();
        double stamp = DroneTelemetryPublisher.UtcSeconds();
        Vector3 root = DroneRosFrames.ToRosWorld(transform.position);
        int[] origin = { Mathf.FloorToInt(root.x/Resolution)-16, Mathf.FloorToInt(root.y/Resolution)-16,
                         Mathf.FloorToInt(root.z/Resolution)-12 };
        byte[] states = new byte[32*32*24];
        for (int x=0; x<32; x++)
        for (int y=0; y<32; y++)
        for (int z=0; z<24; z++)
        {
            Vector3 center = DroneRosFrames.FromRos(new Vector3(origin[0]+x+.5f,origin[1]+y+.5f,origin[2]+z+.5f)*Resolution);
            states[(x*32+y)*24+z] = CellOccupied(center) ? (byte)2 : (byte)1;
        }
        return new Snapshot { session=course.UnitySessionId, reset_sequence=course.ResetSequence,
            sequence=sequence++, stamp=stamp, origin=origin, loaded=handling.HasPackage,
            geometry=Geometry(), states=Convert.ToBase64String(states) };
    }

    /// <summary>Query one world-space cell against physical colliders, excluding this assembly.</summary>
    public bool CellOccupied(Vector3 center)
    {
        int count = Physics.OverlapBoxNonAlloc(center, Vector3.one * (Resolution * .5f), overlaps,
            Quaternion.identity, Physics.AllLayers, QueryTriggerInteraction.Ignore);
        if (count == overlaps.Length) return true; // Saturation is conservative.
        for (int i = 0; i < count; i++)
            if (!overlaps[i].transform.IsChildOf(transform)) return true;
        return false;
    }

    void Update()
    {
        if (!ready || ros == null || !ros.HasConnectionThread || ros.HasConnectionError) return;
        if (Time.realtimeSinceStartupAsDouble < nextCapture) return;
        nextCapture=Time.realtimeSinceStartupAsDouble+.1;
        ros.Publish(Topic,new StringMsg(JsonUtility.ToJson(Capture())));
    }
}
