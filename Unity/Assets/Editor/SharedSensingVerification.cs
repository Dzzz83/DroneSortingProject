using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using UnityEditor.SceneManagement;
using UnityEngine;
using Debug = UnityEngine.Debug;

/// <summary>Batch collider/velocity fixtures and generation measurements; no movement authority.</summary>
public static class SharedSensingVerification
{
    [Serializable] public class Fixture
    {
        public string name;
        public LocalOccupancyPublisher.Snapshot snapshot;
        public float altitude;
        public float[] envelope, channels;
        public double capture_ms, serialize_ms, reference_capture_ms;
        public int json_bytes;
    }
    [Serializable] public class Record { public Fixture[] fixtures; }

    public static void Run()
    {
        string output = Environment.GetEnvironmentVariable("SHARED_SENSING_OUTPUT");
        if (string.IsNullOrEmpty(output)) throw new InvalidOperationException("SHARED_SENSING_OUTPUT is required");
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var obstacle = new GameObject("Scripted obstacle");
        obstacle.transform.position = new Vector3(-1f, 2.8f, 0f);
        obstacle.AddComponent<BoxCollider>().size = new Vector3(.2f, 1f, .2f);
        var mover = obstacle.AddComponent<WaypointObstacleMover>();
        Transform first = Waypoint(new Vector3(1f, 2.8f, 0f));
        Transform second = Waypoint(new Vector3(1f, 2.8f, -2f));
        mover.waypoints = new[] { first, second };
        mover.speed = 1f;
        mover.pauseSeconds = .5f;
        var records = new List<Fixture>();
        var capture = new LocalVoxelCapture();
        mover.Advance(.5f);
        Require(mover.VelocityAt(Vector3.zero) == Vector3.right, "initial move");
        CaptureAll(records, capture, "moving");
        mover.Advance(1.5f);
        Require(mover.VelocityAt(Vector3.zero) == Vector3.zero, "arrival stops");
        CaptureAll(records, capture, "arrival");
        mover.Advance(.5f);
        Require(mover.VelocityAt(Vector3.zero) == Vector3.zero, "paused");
        CaptureAll(records, capture, "paused");
        mover.Advance(.25f);
        Require(mover.VelocityAt(Vector3.zero) == Vector3.back, "turn instant velocity");
        CaptureAll(records, capture, "turned");
        mover.enabled = false;
        Require(mover.VelocityAt(Vector3.zero) == Vector3.zero, "disabled");
        CaptureAll(records, capture, "disabled");

        // A faster overlapping body wins; signed Unity Z becomes signed ROS Y.
        var fast = new GameObject("Physics mover");
        fast.transform.position = obstacle.transform.position;
        fast.AddComponent<BoxCollider>().size = Vector3.one * .3f;
        var body = fast.AddComponent<Rigidbody>();
        body.useGravity = false;
        body.linearVelocity = new Vector3(-2f, 0f, 3f);
        var thin = new GameObject("Thin boundary obstacle");
        thin.transform.position = new Vector3(7.999f, 2.8f, 0f);
        thin.AddComponent<BoxCollider>().size = new Vector3(.002f, 1f, .2f);
        CaptureAll(records, capture, "overlap-boundary");
        // Explicitly verify the producer rather than relying only on cross-language parity.
        var grid = capture.Capture(new Vector3(0f, 2.8f, 0f), null, 64);
        bool found = false;
        foreach (ushort reference in grid.velocityIndices)
        {
            var sample = grid.velocities[reference];
            if (sample.x == -2f && sample.y == 3f) found = true;
        }
        Require(found, "fastest signed physics mover");
        var equal = new GameObject("Equal-speed overlapping mover");
        equal.transform.position = fast.transform.position;
        equal.AddComponent<BoxCollider>().size = Vector3.one * .3f;
        var equalBody = equal.AddComponent<Rigidbody>();
        equalBody.useGravity = false;
        equalBody.linearVelocity = -body.linearVelocity;
        Vector3 expectedVelocity = DroneRosFrames.ToRosWorld(
            EntityId.ToULong(fast.GetComponent<Collider>().GetEntityId()) <
            EntityId.ToULong(equal.GetComponent<Collider>().GetEntityId())
                ? body.linearVelocity : equalBody.linearVelocity);
        CaptureAll(records, capture, "equal-speed-tie");
        grid = capture.Capture(new Vector3(0f, 2.8f, 0f), null, 64);
        found = false;
        foreach (ushort reference in grid.velocityIndices)
        {
            var sample = grid.velocities[reference];
            if (sample.x == 0f && sample.y == 0f && sample.z == 0f) continue;
            found = true;
            Require(sample.x == expectedVelocity.x && sample.y == expectedVelocity.y &&
                sample.z == expectedVelocity.z, "equal-speed entity-ID tie break");
        }
        Require(found, "equal-speed samples present");
        UnityEngine.Object.DestroyImmediate(equal);
        body.linearVelocity = new Vector3(1e-6f, 0f, 0f);
        CaptureAll(records, capture, "slow-mover");
        grid = capture.Capture(new Vector3(0f, 2.8f, 0f), null, 64);
        found = false;
        foreach (ushort reference in grid.velocityIndices)
            if (grid.velocities[reference].x == 1e-6f) found = true;
        Require(found, "small nonzero velocity is not static");
        for (int i = 0; i < 129; i++)
        {
            var crowded = new GameObject("Saturation collider " + i);
            crowded.transform.position = new Vector3(.125f, 2.875f, .125f);
            crowded.AddComponent<BoxCollider>().size = Vector3.one * .1f;
        }
        CaptureAll(records, capture, "saturated");
        grid = capture.Capture(new Vector3(0f, 2.8f, 0f), null, 64);
        int saturatedCell = (32 * 64 + 32) * 24 + 12;
        Require(grid.states[saturatedCell] == 2 && !grid.velocities[grid.velocityIndices[saturatedCell]].valid,
            "saturation remains occupied with unknown velocity");
        EditorSceneManager.OpenScene("Assets/Scenes/TwoWarehouseDelivery.unity");
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        foreach (Vector3 position in new[] { new Vector3(34f, 2.8f, 50f),
            new Vector3(30f, 2.8f, 75f), new Vector3(34f, 2.8f, 118f) })
            CaptureAll(records, capture, "warehouse-" + position.z, position, course.drone.transform);
        File.WriteAllText(output, JsonUtility.ToJson(new Record { fixtures = records.ToArray() }));
        Debug.Log("SHARED_SENSING_PASSED fixtures=" + records.Count);
    }

    static Transform Waypoint(Vector3 position)
    {
        var point = new GameObject("World waypoint");
        point.transform.position = position;
        return point.transform;
    }

    static void CaptureAll(List<Fixture> records, LocalVoxelCapture capture, string name,
        Vector3? root = null, Transform excluded = null)
    {
        Vector3 position = root ?? new Vector3(0f, 2.8f, 0f);
        foreach (int side in new[] { 64, 48, 32 })
        {
            var watch = Stopwatch.StartNew();
            var grid = capture.Capture(position, excluded, side);
            double captureMs = watch.Elapsed.TotalMilliseconds;
            watch.Restart();
            var reference = capture.Capture(position, excluded, side, skipEmptyChunks: false);
            double referenceMs = watch.Elapsed.TotalMilliseconds;
            Require(System.Linq.Enumerable.SequenceEqual(grid.states, reference.states), "chunk occupancy equivalence");
            for (int i = 0; i < grid.states.Length; i++)
            {
                var actual = grid.velocities[grid.velocityIndices[i]];
                var expected = reference.velocities[reference.velocityIndices[i]];
                Require(actual.valid == expected.valid && actual.x == expected.x && actual.y == expected.y &&
                    actual.z == expected.z, "chunk velocity equivalence");
            }
            var snapshot = new LocalOccupancyPublisher.Snapshot { session = "shared-fixtures", sequence = records.Count,
                reset_sequence = 0, stamp = 100d, origin = grid.origin, shape = grid.shape, loaded = true,
                geometry = new[] { new LocalOccupancyPublisher.Box { bounds = new[] { -1.33f, -1.33f, -1.25f, 1.33f, 1.33f, .522f } } },
                states = Convert.ToBase64String(grid.states), velocity_indices = LocalVoxelCapture.EncodeIndices(grid.velocityIndices),
                velocities = grid.velocities };
            watch.Restart();
            string json = JsonUtility.ToJson(snapshot);
            double serializeMs = watch.Elapsed.TotalMilliseconds;
            records.Add(new Fixture { name = name + "-" + side, snapshot = snapshot, altitude = 2.8f,
                envelope = new[] { 1.58f, 1.58f, 1.50f, .772f }, capture_ms = captureMs, reference_capture_ms = referenceMs,
                serialize_ms = serializeMs, json_bytes = System.Text.Encoding.UTF8.GetByteCount(json),
                channels = LocalGridProjection.Project(grid, 2.8f, 1.58f, 1.58f, 1.50f, .772f) });
        }
    }

    static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException("Shared sensing verification failed: " + message);
    }
}
