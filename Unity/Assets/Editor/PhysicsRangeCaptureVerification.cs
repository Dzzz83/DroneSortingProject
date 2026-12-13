using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using System.Threading.Tasks;
using DroneDelivery;
using UnityEngine;

/// <summary>Independent physics-pose and first-hit controls for study range capture.</summary>
public static class PhysicsRangeCaptureVerification
{
    static void Require(bool condition, string message)
    {
        if (!condition) throw new InvalidOperationException(message);
    }

    public static async Task<string> RunControls(string output, int layers = 16, bool densityPairs = false)
    {
        Require(Application.isPlaying, "Run range controls in Play Mode.");
        Directory.CreateDirectory(output);
        var root = new GameObject("Range pose control");
        root.SetActive(false);
        var payload = GameObject.CreatePrimitive(PrimitiveType.Cube);
        payload.name = "Range control detached package";
        payload.transform.position = new Vector3(1100, 1000, 1000);
        payload.AddComponent<Rigidbody>().isKinematic = true;
        var package = payload.AddComponent<DeliveryPackage>();
        var body = root.AddComponent<Rigidbody>();
        body.useGravity = false;
        body.interpolation = RigidbodyInterpolation.Interpolate;
        root.transform.position = new Vector3(1000, 1000, 1000);
        var handling = root.AddComponent<PackageHandling>();
        var publisher = root.AddComponent<DroneCameraPublisher>();
        publisher.enabled = false;
        var course = root.AddComponent<WarehouseCourse>();
        course.drone = handling;
        course.package = package;
        course.enabled = false;
        var solid = GameObject.CreatePrimitive(PrimitiveType.Cube);
        solid.name = "Range control body";
        solid.transform.SetParent(root.transform, false);
        solid.transform.localPosition = new Vector3(0, -1, 0);
        solid.transform.localScale = new Vector3(.6f, .5f, .6f);
        root.SetActive(true);
        var target = GameObject.CreatePrimitive(PrimitiveType.Cube);
        target.name = "Range control external target";
        target.transform.position = root.transform.position + Vector3.forward * 4;
        target.transform.localScale = new Vector3(20, 20, .1f);
        var head = new StudySensorRig.Head {
            id = "range", kind = "lidar", required = true, width = 128, height = layers,
            mount_position = new Vector3(.13f, .85f, .07f), mount_rotation = Quaternion.Euler(4, 13, 2),
            horizontal_fov_degrees = 360, vertical_fov_degrees = 90,
            minimum_range = .3f, maximum_range = 15, interval_seconds = .1f,
            housing_model = "below_aperture_box_v1"
        };
        var configuration = new StudySensorRig.Configuration { schema_version = 1, id = "physics-range-control", sources = new[] { head } };
        File.WriteAllText(Path.Combine(output, "configuration.json"), JsonUtility.ToJson(configuration, true));
        var reports = new List<object>();
        StudySensorRig rig = null;
        try
        {
            rig = new StudySensorRig(configuration, handling);
            body.linearVelocity = new Vector3(.4f, .1f, .2f);
            body.angularVelocity = new Vector3(.2f, .4f, .1f);
            double deadline = Time.realtimeSinceStartupAsDouble + 3;
            int checkedFrames = 0;
            while (checkedFrames < 8 && Time.realtimeSinceStartupAsDouble < deadline)
            {
                await Task.Delay(20);
                Physics.SyncTransforms();
                float translation = Vector3.Distance(body.position, root.transform.position);
                float rotation = Quaternion.Angle(body.rotation, root.transform.rotation);
                if (translation < .0005f || rotation < .01f) continue;
                var acquisition = rig.Acquire(0, "moving-independent-control");
                StudySensorRig.Save(acquisition, output);
                Check(acquisition, head, body, handling, reports);
                CheckSelfBounds(acquisition.record, handling);
                if (densityPairs)
                    StudyDensityVerification.CapturePair(rig, configuration, handling,
                        Path.Combine(output, "pair-" + checkedFrames), layers * 2);
                var assembly = StudyGeometryAudit.Capture(handling);
                Require(Vector3.Distance(assembly.root_unity_world, body.position) < .00001f,
                    "Setup assembly root differs from the physics query root.");
                reports.Add(new { setup_root_error_m = Vector3.Distance(assembly.root_unity_world, body.position) });
                Require(Vector3.Distance(acquisition.record.root, DroneRosFrames.ToRosWorld(body.position)) < .00001f,
                    "Range metadata follows visual root instead of physics root.");
                reports.Add(new { translation_m = translation, rotation_degrees = rotation });
                checkedFrames++;
            }
            Require(checkedFrames == 8, "Did not observe eight translated and rotated interpolation differences.");
            body.linearVelocity = body.angularVelocity = Vector3.zero;
            body.interpolation = RigidbodyInterpolation.None;
            body.position = new Vector3(1000, 1000, 1000);
            body.rotation = Quaternion.identity;
            await Task.Delay(30);
            rig.Dispose();
            rig = null;
            // Single centre beams exercise the same range branch for both head kinds.
            foreach (string kind in new[] { "lidar", "tof" })
            {
                var centre = new StudySensorRig.Head { id = "centre-" + kind, kind = kind, required = true,
                    width = 1, height = 1, mount_position = new Vector3(0, .85f, 0), mount_rotation = Quaternion.identity,
                    horizontal_fov_degrees = 60, vertical_fov_degrees = 45,
                    minimum_range = .3f, maximum_range = 5, interval_seconds = .1f };
                var config = new StudySensorRig.Configuration { schema_version = 1, id = "centre-control", sources = new[] { centre } };
                using (var centreRig = new StudySensorRig(config, handling))
                {
                    var origin = body.position + centre.mount_position;
                    foreach (var test in new (float distance, byte state)[] { (2f, 1), (.1f, 0), (8f, 2), (0f, 0) })
                    {
                        target.transform.localScale = Vector3.one * .05f;
                        target.transform.position = origin + Vector3.forward * test.distance;
                        Physics.SyncTransforms();
                        var acquisition = centreRig.Acquire(0, "boundary");
                        Require(acquisition.states[0] == test.state, kind + " boundary state at " + test.distance);
                        Check(acquisition, centre, body, handling, reports);
                    }
                    // A genuine body return remains self, rather than seeing the target behind it.
                    target.transform.position = origin + Vector3.forward * 2;
                    solid.transform.localPosition = centre.mount_position + Vector3.forward;
                    Physics.SyncTransforms();
                    var self = centreRig.Acquire(0, "self-boundary");
                    Require(self.states[0] == 3 && self.samples[0] < 1, "Self return was extended to external target.");
                    Check(self, centre, body, handling, reports);
                    // An obstacle immediately in front of the body must stay external.
                    target.transform.position = origin + Vector3.forward * .65f;
                    Physics.SyncTransforms();
                    var adjacent = centreRig.Acquire(0, "adjacent-external");
                    Require(adjacent.states[0] == 1, "Body self geometry hides a nearby external obstacle.");
                    var endpoint = DroneRosFrames.ToRosWorld(origin + Vector3.forward * adjacent.samples[0]);
                    for (int part = 0; part < adjacent.record.self_geometry.self_min.Length; part++)
                    {
                        var low = adjacent.record.self_geometry.self_min[part];
                        var high = adjacent.record.self_geometry.self_max[part];
                        Require(endpoint.x < low.x - .002f || endpoint.x > high.x + .002f ||
                            endpoint.y < low.y - .002f || endpoint.y > high.y + .002f ||
                            endpoint.z < low.z - .002f || endpoint.z > high.z + .002f,
                            "Physics self bounds engulf the adjacent external hit.");
                    }
                    Check(adjacent, centre, body, handling, reports);
                    solid.transform.localPosition = new Vector3(0, -1, 0);
                }
                await Task.Delay(20); // Dispose retires each temporary housing before the next head.
            }
            File.WriteAllText(Path.Combine(output, "controls.json"), Newtonsoft.Json.JsonConvert.SerializeObject(new { passed = true, reports }, Newtonsoft.Json.Formatting.Indented));
            return "Physics range controls passed.";
        }
        catch (Exception error)
        {
            File.WriteAllText(Path.Combine(output, "failure.txt"), error.ToString());
            throw;
        }
        finally
        {
            rig?.Dispose();
            UnityEngine.Object.Destroy(root);
            UnityEngine.Object.Destroy(payload);
            UnityEngine.Object.Destroy(target);
        }
    }

    public static async Task<string> RunWarehouse(string configurationPath, string output, bool loaded = true, bool live = false)
    {
        StudySensorCaptureVerification.BeginWarehouse(configurationPath, output, live, loaded, captureSeconds: 15);
        var reports = new List<object>();
        Exception failure = null;
        try
        {
            await Until(() => File.Exists(Path.Combine(output, "assembly-geometry.json")), 70);
            var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
            var handling = course.drone;
            var body = handling.GetComponent<Rigidbody>();
            Require(handling.HasPackage == loaded, "Fixture load state mismatch.");
            var configuration = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(configurationPath));
            // Reuse the fixture's actual producer; never create overlapping sensor housings.
            var field = typeof(StudySensorCaptureVerification).GetField("rig",
                System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Static);
            var rig = (StudySensorRig)field.GetValue(null);
            int index = Array.FindIndex(configuration.sources, head => head.kind == "lidar");
            var head = configuration.sources[index];
            string samples = Path.Combine(output, "pose-audits");
            int moving = 0;
            for (int audit = 0; audit < 100; audit++)
            {
                Require(EditorApplication.isPlaying, "Warehouse stopped during range audit.");
                Physics.SyncTransforms();
                float difference = Vector3.Distance(body.position, handling.transform.position);
                if (difference > .000001f) moving++;
                var acquisition = rig.Acquire(index, "physics-pose-audit");
                StudySensorRig.Save(acquisition, samples);
                Check(acquisition, head, body, handling, reports);
                CheckSelfBounds(acquisition.record, handling);
                reports.Add(new { audit, visual_physics_difference_m = difference,
                    edge_8_state = acquisition.states[15 * head.width + 8],
                    edge_119_state = acquisition.states[15 * head.width + 119],
                    root = new[] { acquisition.record.root.x, acquisition.record.root.y, acquisition.record.root.z },
                    source = new[] { acquisition.record.position.x, acquisition.record.position.y, acquisition.record.position.z } });
                await Task.Delay(25);
            }
            Require(moving > 0, "Warehouse audit never observed a visual/physics difference.");
        }
        catch (Exception error) { failure = error; }
        await Until(() => File.Exists(Path.Combine(output, "capture-result.txt")), 90);
        await Until(() => !EditorApplication.isPlayingOrWillChangePlaymode, 20);
        string physical = File.ReadAllText(Path.Combine(output, "capture-result.txt"));
        File.WriteAllText(Path.Combine(output, "range-pose-checks.json"), Newtonsoft.Json.JsonConvert.SerializeObject(
            new { passed = failure == null && physical.StartsWith("exit=0 "), loaded, live, physical,
                failure = failure?.ToString(), reports }, Newtonsoft.Json.Formatting.Indented));
        if (failure != null) throw failure;
        Require(physical.StartsWith("exit=0 "), physical);
        return "Warehouse range pose and physical checks passed: " + output;
    }

    static async Task Until(Func<bool> ready, double seconds)
    {
        double deadline = EditorApplication.timeSinceStartup + seconds;
        while (!ready())
        {
            if (EditorApplication.timeSinceStartup > deadline) throw new TimeoutException("Range verification wait expired.");
            await Task.Delay(10);
        }
    }

    internal static void CheckSelfBounds(StudySensorRig.Record record, PackageHandling handling)
    {
        var renderers = new List<Renderer>(handling.GetComponentsInChildren<Renderer>());
        if (handling.HasPackage && !handling.HeldPackage.transform.IsChildOf(handling.transform))
            renderers.AddRange(handling.HeldPackage.GetComponentsInChildren<Renderer>());
        int count = 0;
        foreach (var renderer in renderers)
        {
            if (!renderer.enabled || !renderer.gameObject.activeInHierarchy) continue;
            var owner = renderer.GetComponentInParent<Rigidbody>();
            Vector3 low = Vector3.positiveInfinity, high = Vector3.negativeInfinity;
            Bounds local = renderer.localBounds;
            for (int x = -1; x <= 1; x += 2)
            for (int y = -1; y <= 1; y += 2)
            for (int z = -1; z <= 1; z += 2)
            {
                // Independent world/owner inverse route, rather than the production local hierarchy matrix.
                Vector3 corner = local.center + Vector3.Scale(local.extents, new Vector3(x, y, z));
                Vector3 relative = owner.transform.InverseTransformPoint(renderer.transform.TransformPoint(corner));
                Vector3 point = owner.position + owner.rotation * relative;
                low = Vector3.Min(low, point);
                high = Vector3.Max(high, point);
            }
            Require(Vector3.Distance(record.self_geometry.self_min[count], DroneRosFrames.ToRosWorld(low)) < .0002f &&
                Vector3.Distance(record.self_geometry.self_max[count], DroneRosFrames.ToRosWorld(high)) < .0002f,
                "Physics self bounds differ from independent renderer corners: " + renderer.name);
            count++;
        }
        Require(count == record.self_geometry.self_min.Length, "Missing or extra physics self bounds.");
        Require(record.self_geometry.seconds == record.seconds && record.self_geometry.nanoseconds == record.nanoseconds &&
            record.self_geometry.session == record.session && record.self_geometry.reset_sequence == record.reset_sequence,
            "Self geometry identity differs from acquisition.");
    }

    internal static void Check(StudySensorRig.Acquisition acquisition, StudySensorRig.Head head,
        Rigidbody body, PackageHandling handling, List<object> reports, List<object> firstHits = null)
    {
        Vector3 origin = body.position + body.rotation * head.mount_position;
        Quaternion rotation = body.rotation * head.mount_rotation;
        Require(Vector3.Distance(acquisition.record.position, DroneRosFrames.ToRosWorld(origin)) < .00001f,
            "Range source is not at the independently expected physics mount.");
        Require(Vector3.Distance(acquisition.record.rotation * Vector3.forward,
            DroneRosFrames.ToRosWorld(rotation * Vector3.forward)) < .000001f &&
            Vector3.Distance(acquisition.record.rotation * Vector3.up,
            DroneRosFrames.ToRosWorld(rotation * Vector3.down)) < .000001f,
            "Published optical axes differ from the physics ray orientation.");
        int external = 0, self = 0, invalid = 0, clear = 0;
        bool inside = Physics.OverlapSphere(origin, .001f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore).Length != 0;
        for (int row = 0; row < head.height; row++)
        for (int column = 0; column < head.width; column++)
        {
            // Literal calibrated angular equations, independent of StudySensorRig.Beam.
            float x = (column + .5f) / head.width * 2 - 1, y = (row + .5f) / head.height * 2 - 1;
            float azimuth = x * head.horizontal_fov_degrees * Mathf.Deg2Rad / 2;
            float elevation = -y * head.vertical_fov_degrees * Mathf.Deg2Rad / 2;
            Vector3 direction = head.kind == "lidar"
                ? new Vector3(Mathf.Sin(azimuth)*Mathf.Cos(elevation), Mathf.Sin(elevation), Mathf.Cos(azimuth)*Mathf.Cos(elevation))
                : new Vector3(x*Mathf.Tan(head.horizontal_fov_degrees*Mathf.Deg2Rad/2), -y*Mathf.Tan(head.vertical_fov_degrees*Mathf.Deg2Rad/2), 1).normalized;
            direction = rotation * direction;
            byte expected = 0;
            float distance = 0;
            float? firstHitDistance = null;
            string colliderPath = inside ? "aperture_overlap" : "no_hit";
            if (!inside)
            {
                if (!Physics.Raycast(origin, direction, out var hit, head.maximum_range, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                { expected = 2; distance = head.maximum_range; }
                else
                {
                    firstHitDistance = hit.distance;
                    colliderPath = hit.collider.name;
                    for (Transform parent = hit.collider.transform.parent; parent != null; parent = parent.parent)
                        colliderPath = parent.name + "/" + colliderPath;
                    if (hit.distance >= head.minimum_range)
                    {
                        expected = hit.transform.IsChildOf(handling.transform) ||
                            handling.HasPackage && hit.transform.IsChildOf(handling.HeldPackage.transform) ? (byte)3 : (byte)1;
                        distance = hit.distance;
                    }
                }
            }
            int sample = row * head.width + column;
            Require(acquisition.states[sample] == expected && Mathf.Abs(acquisition.samples[sample] - distance) < .0001f,
                "Independent physics first-hit mismatch at " + row + "/" + column);
            firstHits?.Add(new { row, column, state = expected, collider_path = colliderPath,
                first_hit_distance_m = firstHitDistance });
            if (expected == 0) invalid++; else if (expected == 1) external++; else if (expected == 2) clear++; else self++;
        }
        if (head.id == "range") Require(external > 0 && clear > 0 && invalid > 0, "Moving control lacks external, clear or true invalid rays.");
        reports.Add(new { source = head.id, external, self, invalid, clear });
    }
}
