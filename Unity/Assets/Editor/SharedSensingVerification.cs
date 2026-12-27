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
        CheckVisibility();
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        CheckEmergingMover();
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
        Benchmark(new Vector3(30f, 2.8f, 75f), course.drone.transform);
        File.WriteAllText(output, JsonUtility.ToJson(new Record { fixtures = records.ToArray() }));
        Debug.Log("SHARED_SENSING_PASSED fixtures=" + records.Count);
    }

    static void CheckEmergingMover()
    {
        var capture = new LocalVoxelCapture(occluded: true);
        var eye = new Vector3(.125f, 2.875f, .125f);
        var wall = new GameObject("Screen");
        wall.transform.position = eye + Vector3.right * 1.5f;
        wall.AddComponent<BoxCollider>().size = new Vector3(.1f, 2f, 1.5f);
        var empty = capture.Capture(eye, null, 32);

        var body = new GameObject("Crossing mover");
        body.transform.position = eye + Vector3.right * 3f;
        body.AddComponent<BoxCollider>().size = Vector3.one * .2f;
        var mover = body.AddComponent<WaypointObstacleMover>();
        var goal = Waypoint(body.transform.position + Vector3.forward * 3.5f);
        mover.waypoints = new[] { goal };
        mover.speed = 1f;
        mover.Advance(.1f);
        Require(JsonUtility.ToJson(empty) == JsonUtility.ToJson(capture.Capture(eye, null, 32)),
            "a hidden moving collider changed the snapshot");
        mover.Advance(2.9f);
        var revealed = capture.Capture(eye, null, 32);
        Require(Array.Exists(revealed.velocities, v => v.y == 1f), "missing emerging mover velocity");
        UnityEngine.Object.DestroyImmediate(body);
        UnityEngine.Object.DestroyImmediate(goal.gameObject);
        UnityEngine.Object.DestroyImmediate(wall);
    }

    static void CheckVisibility()
    {
        // Independent segment/box check on a small wall with a low opening.
        const int n = 9;
        var blockers = new List<Bounds>();
        var states = new byte[n * n * n];
        var indices = new ushort[states.Length];
        for (int i = 0; i < states.Length; i++)
        {
            int x = i / (n * n), y = i / n % n, z = i % n;
            bool wall = x == 4 && (y != 4 || z > 4);
            states[i] = wall ? (byte)2 : (byte)1;
            if (wall) blockers.Add(new Bounds(new Vector3(x + .5f, y + .5f, z + .5f), Vector3.one));
        }
        LocalVoxelCapture.Grid Observe(Vector3 eye, bool mover)
        {
            var grid = new LocalVoxelCapture.Grid {
                shape = new[] { n, n, n }, origin = new int[3], states = (byte[])states.Clone(),
                velocityIndices = (ushort[])indices.Clone(),
                velocities = new[] { new LocalVoxelCapture.Velocity(), new LocalVoxelCapture.Velocity { valid = false },
                    new LocalVoxelCapture.Velocity { x = 2 } }
            };
            if (mover)
            {
                int cell = (7 * n + 1) * n + 2;
                grid.states[cell] = 2;
                grid.velocityIndices[cell] = 2;
            }
            VoxelVisibility.Filter(grid, eye * LocalVoxelCapture.Resolution);
            return grid;
        }
        var start = new Vector3(1.5f, 1.5f, 2.5f);
        var hidden = Observe(start, true);
        Require(JsonUtility.ToJson(hidden) == JsonUtility.ToJson(Observe(start, false)), "hidden mover leak");
        Require(Observe(new Vector3(6, 1, 2), true).velocities.Length == 3, "revealed mover");
        foreach (var eye in new[] { start, new Vector3(1.25f, 4.5f, 2.375f), new Vector3(6.5f, 7.5f, 6.5f) })
        {
            var actual = Observe(eye, false);
            for (int i = 0; i < states.Length; i++)
            {
                var target = new Vector3(i / (n * n) + .5f, i / n % n + .5f, i % n + .5f);
                var sight = new Ray(eye, target - eye);
                bool blocked = blockers.Exists(box => box.center != target &&
                    box.IntersectRay(sight, out float distance) && distance < Vector3.Distance(eye, target));
                Require(actual.states[i] == (blocked ? 0 : states[i]), $"visibility {eye} to {target}");
            }
        }
    }

    static void Benchmark(Vector3 position, Transform excluded)
    {
        foreach (int side in new[] { 32, 48, 64 })
        foreach (bool occluded in new[] { false, true })
        {
            var capture = new LocalVoxelCapture(occluded);
            capture.Capture(position, excluded, side);
            var times = new double[20];
            var timer = new Stopwatch();
            for (int i = 0; i < times.Length; i++)
            {
                timer.Restart();
                capture.Capture(position, excluded, side);
                times[i] = timer.Elapsed.TotalMilliseconds;
            }
            Array.Sort(times);
            Debug.Log($"CAPTURE side={side} occluded={occluded} median_ms={(times[9]+times[10])/2:F2} p95_ms={times[18]:F2}");
        }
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
