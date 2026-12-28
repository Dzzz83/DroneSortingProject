using System;
using System.Collections.Generic;
using System.IO;
using System.Reflection;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Deterministic traffic and real voxel-sensing controls; never saves the fixture scene.</summary>
public static class DynamicForkliftVerification
{
    [Serializable]
    sealed class Report { public string[] checks; }

    public static void Run()
    {
        if (EditorApplication.isPlayingOrWillChangePlaymode)
            throw new InvalidOperationException("Forklift controls require Edit Mode.");
        string output = Environment.GetEnvironmentVariable("DYNAMIC_FORKLIFT_OUTPUT");
        if (string.IsNullOrEmpty(output) || File.Exists(output))
            throw new InvalidOperationException("Set DYNAMIC_FORKLIFT_OUTPUT to a new report path.");
        WarehouseVerification.ValidateScene();
        ExtendedYardSetup.ValidateLayout();
        var traffic = GameObject.Find(ExtendedYardSetup.FirstCollider).GetComponent<DynamicForklift>();
        Require(traffic && traffic.enabled && traffic.mode == DynamicForklift.TrafficMode.Approach,
            "saved scene enables approach traffic");
        Require(traffic.visual && traffic.collisionBox && traffic.course && traffic.views,
            "saved scene references");
        Require(traffic.gameObject == traffic.collisionBox.gameObject &&
            !traffic.transform.IsChildOf(traffic.visual), "velocity provider belongs to collision object");
        Require(traffic.travel == new Vector3(4f, 0f, 0f) && traffic.forkliftSpeed == 2.5f &&
            traffic.stopAtEnd && traffic.prediction.advanceSeconds == .5f, "saved crossing settings");
        Require(!traffic.collisionBox.isTrigger && !traffic.gameObject.isStatic,
            "moving solid collider is not static");
        string original = UnityEngine.SceneManagement.SceneManager.GetActiveScene().path;
        float originalStep = Time.fixedDeltaTime;
        var checks = new List<string> { "saved scene wiring and crossing settings" };
        Replay(traffic, checks);
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        try
        {
            Time.fixedDeltaTime = .02f;
            var yard = new GameObject("Yard");
            var box = GameObject.CreatePrimitive(PrimitiveType.Cube);
            box.name = "Forklift collider";
            box.transform.SetParent(yard.transform);
            box.transform.position = new Vector3(0f, 2.8f, 0f);
            var visual = new GameObject("Forklift visual");
            visual.transform.SetParent(yard.transform);
            visual.transform.position = box.transform.position;
            var stationary = GameObject.CreatePrimitive(PrimitiveType.Cube);
            stationary.name = "Static yard sibling";
            stationary.transform.SetParent(yard.transform);
            stationary.transform.position = new Vector3(3f, 2.8f, 0f);
            var drone = new GameObject("Tracked drone");
            drone.transform.position = new Vector3(-5f, 2.8f, -10f);
            var course = new GameObject("Course").AddComponent<WarehouseCourse>();
            var views = new GameObject("Views").AddComponent<WarehouseCourseViews>();
            views.drone = drone.transform;
            traffic = box.AddComponent<DynamicForklift>();
            traffic.travel = Vector3.left * 10f;
            traffic.visual = visual.transform;
            traffic.collisionBox = box.GetComponent<BoxCollider>();
            traffic.course = course;
            traffic.views = views;
            Callback(traffic, "Start")();
            Action update = Callback(traffic, "FixedUpdate");
            Vector3 start = box.transform.position;
            var capture = new LocalVoxelCapture();

            Step(update, 10);
            Require(box.transform.position == start && traffic.Velocity == Vector3.zero,
                "stationary approach does not trigger");
            checks.Add("stationary drone does not trigger");
            bool outbound = false, returning = false, holding = false;
            int holdSteps = 0;
            for (int step = 0; step < 2400; step++)
            {
                if (!outbound) drone.transform.position += Vector3.forward * (.6f * Time.fixedDeltaTime);
                Step(update, 1);
                Require((box.transform.position - visual.transform.position).sqrMagnitude < 1e-8f,
                    "visual and collision remain aligned");
                if (traffic.Velocity.x < 0f && !outbound)
                {
                    Require(Mathf.Abs(traffic.EstimatedArrival - 6f) < .03f, "six second trigger");
                    outbound = true;
                    Require(drone.transform.position.z < 0f, "crossing triggers before arrival");
                    CheckVelocity(capture, box.transform.position, -5f / traffic.EstimatedArrival, "outbound sensor velocity");
                    CheckVelocity(capture, stationary.transform.position, 0f, "static sibling velocity");
                    checks.Add("approach trigger, outbound velocity and static sibling isolation");
                }
                if (Mathf.Abs(box.transform.position.x + 10f) < 1e-4f && traffic.Velocity == Vector3.zero)
                {
                    holding = true;
                    holdSteps++;
                }
                if (traffic.Velocity.x > 1f && !returning)
                {
                    returning = true;
                    CheckVelocity(capture, box.transform.position, 2.5f, "return sensor velocity");
                    checks.Add("return sensor velocity");
                }
            }
            Require(outbound && returning && holding && holdSteps >= 249,
                "outbound, five-second hold and return complete");
            Require((box.transform.position - start).sqrMagnitude < 1e-8f && traffic.Velocity == Vector3.zero,
                "one-shot traffic finishes at rest");
            checks.Add("aligned motion, hold duration and one-shot return");

            traffic.ResetTraffic();
            Require(box.transform.position == start && traffic.Velocity == Vector3.zero &&
                float.IsPositiveInfinity(traffic.EstimatedArrival), "reset clears traffic state");
            drone.transform.position = new Vector3(-5f, 2.8f, -1f);
            Step(update, 1);
            drone.transform.position += Vector3.forward * .012f;
            Step(update, 1);
            Require(traffic.Velocity.x < -1f, "reset permits another approach");
            traffic.enabled = false;
            Require(traffic.VelocityAt(box.transform.position) == Vector3.zero,
                "disabled mover reports zero velocity");
            traffic.enabled = true;
            views.drone = null;
            Step(update, 1);
            Require(traffic.Velocity.x < -2f, "committed crossing continues without target");
            views.drone = drone.transform;
            traffic.mode = DynamicForklift.TrafficMode.Parked;
            Step(update, 1);
            Require(box.transform.position == start && traffic.Velocity == Vector3.zero,
                "parked mode restores rest");
            checks.Add("reset, rearm, disabled, missing-target and parked boundaries");
            // Reuse the fixture for a second direction. It must publish ROS Y
            // velocity (Unity Z), finish at its endpoint and reset to its start.
            traffic.mode = DynamicForklift.TrafficMode.Approach;
            traffic.travel = new Vector3(12.5f, 0f, -4f);
            traffic.turnRadius = 4f;
            traffic.forkliftSpeed = 2f;
            traffic.stopAtEnd = true;
            traffic.ResetTraffic();
            drone.transform.position = new Vector3(10f, 2.8f, -8f);
            Step(update, 3);
            Require(traffic.Velocity == Vector3.zero, "stationary drone does not trigger longitudinal traffic");
            // Accelerate from rest and allow the approach filter to settle.
            for (int i = 0; i < 110 && traffic.Velocity == Vector3.zero; ++i)
            {
                drone.transform.position += Vector3.forward * .012f;
                Step(update, 1);
            }
            Require(traffic.Velocity.z < -1f && drone.transform.position.z < -4f,
                "longitudinal approach triggers before arrival");
            CheckVelocity(capture, box.transform.position, traffic.Velocity.x,
                "turn sensor velocity", traffic.Velocity.z);
            for (int i = 0; i < 180; i++)
            {
                Step(update, 1);
                Require(Mathf.Abs(traffic.Velocity.magnitude - 2f) < .001f,
                    "constant speed through turn and onto straight with stopped drone");
            }
            CheckVelocity(capture, stationary.transform.position, 0f, "static sibling remains zero");
            Step(update, 300);
            Require(Vector3.Distance(box.transform.position, start + traffic.travel) < .001f &&
                Vector3.Distance(box.transform.position, visual.transform.position) < .001f &&
                traffic.Velocity == Vector3.zero, "longitudinal traffic parks at end");
            traffic.ResetTraffic();
            Require(box.transform.position == start && visual.transform.position == start &&
                traffic.Velocity == Vector3.zero, "longitudinal traffic reset restores start");
            checks.Add("extended scene geometry, longitudinal approach, ROS Y velocity, park and reset");
            File.WriteAllText(output, JsonUtility.ToJson(new Report { checks = checks.ToArray() }, true));
            Debug.Log("DYNAMIC_FORKLIFT_PASSED checks=" + checks.Count);
        }
        finally
        {
            Time.fixedDeltaTime = originalStep;
            EditorSceneManager.OpenScene(original);
        }
    }

    // Approximate the dashboard trace in world metres. Ignore avoidance and
    // continue through each contact so all three can be checked in one pass.
    static void Replay(DynamicForklift first, List<string> checks)
    {
        var second = GameObject.Find(ExtendedYardSetup.SecondCollider).GetComponent<DynamicForklift>();
        var walker = UnityEngine.Object.FindFirstObjectByType<DoorCrossing>();
        var flag = walker.flag.GetComponent<BoxCollider>();
        var drone = first.course.drone.transform;
        var body = drone.GetComponentsInChildren<BoxCollider>();
        bool Contact(BoxCollider obstacle)
        {
            foreach (var part in body)
                if (part.enabled && Physics.ComputePenetration(part, part.transform.position,
                    part.transform.rotation, obstacle, obstacle.transform.position,
                    obstacle.transform.rotation, out _, out float depth) && depth > .002f)
                    return true;
            return false;
        }
        first.views.drone = drone;
        Callback(first, "Start")();
        Callback(second, "Start")();
        Callback(walker, "Awake")();
        var stepA = Callback(first, "FixedUpdate");
        var stepB = Callback(second, "FixedUpdate");
        var stepW = Callback(walker, "FixedUpdate");
        var home = walker.transform.position;
        Require(second.prediction.leadSeconds == 5.5f && second.prediction.advanceSeconds == .5f &&
            second.recheckSeconds == 3f && second.forkliftSpeed == 2.7f &&
            first.prediction.fallbackRadius == 0f, "Forklift2 timing and isolated fallback");
        drone.position = new Vector3(48, 3, 116);
        stepB();
        drone.position += Vector3.left * .03f;
        stepB();
        Require(second.Velocity == Vector3.zero, "outside Forklift2 fallback radius");
        drone.position = new Vector3(46, 3, 116);
        Step(stepB, 5);
        drone.position += Vector3.right * .03f;
        stepB();
        Require(second.Velocity == Vector3.zero, "no Forklift2 launch on hover or retreat");
        // Avoid cancelling the preceding retreat in the velocity average.
        drone.position += Vector3.left * .04f;
        stepB();
        Require(float.IsPositiveInfinity(second.EstimatedArrival) && second.Velocity.z < 0f &&
            Mathf.Abs(second.Velocity.magnitude - second.Length / 10f) < .01f, "Forklift2 lateral fallback speed");
        second.ResetTraffic();
        checks.Add("Forklift2 proximity fallback retains ten-second pace");
        drone.position = new Vector3(36, 3, walker.flag.position.z + .2f);
        stepW();
        drone.position += Vector3.left * .03f;
        stepW();
        Require(walker.transform.position == home, "no pedestrian launch after crossing");
        drone.position = new Vector3(36, 3, walker.flag.position.z - 1f);
        Step(stepW, 10);
        drone.position += Vector3.right * .03f;
        stepW();
        Require(walker.transform.position == home, "hover and retreat near door");
        drone.position += Vector3.left * .03f;
        stepW();
        Require(float.IsPositiveInfinity(walker.prediction.Eta) &&
            Mathf.Abs(walker.VelocityAt(home).x + walker.walkingSpeed) < .001f,
            "lateral approach triggers pedestrian fallback");
        Step(stepW, Mathf.CeilToInt(15f / (walker.walkingSpeed * Time.fixedDeltaTime)));
        Require(Mathf.Abs(walker.transform.position.x - 25f) < .01f &&
            walker.VelocityAt(home) == Vector3.zero, "worker clears detour and stops");
        checks.Add("pedestrian fallback on lateral approach only, no hover, retreat or late launch");
        foreach (float x in new[] { 30f, 46f })
        {
            first.ResetTraffic();
            drone.position = new Vector3(x, 3, 75);
            stepA();
            for (int i = 0; i < 150 && first.Velocity == Vector3.zero; i++)
            {
                drone.position += Vector3.forward * Time.fixedDeltaTime;
                stepA();
            }
            Require(Mathf.Abs(first.EstimatedArrival - 8.5f) < .04f &&
                first.Velocity.x * (x - 43f) > 0f, "bidirectional launch");
            drone.position = new Vector3(86f - x, 3, 80);
            Step(stepA, Mathf.RoundToInt(8f / Time.fixedDeltaTime) - 1);
            Require(Mathf.Abs(first.collisionBox.bounds.center.x - x) < .1f, "crosses 0.5 seconds early");
            Step(stepA, Mathf.CeilToInt(12f / Time.fixedDeltaTime));
            float endX = x < 43f ? 29f : 47f;
            Require(Mathf.Abs(first.collisionBox.bounds.center.x - endX) < .01f &&
                first.Velocity == Vector3.zero, "no return through the drone route");
        }
        checks.Add("early forward and reverse passes park until reset");
        second.ResetTraffic();
        drone.position = new Vector3(40f, 3, 112);
        stepB();
        for (int i = 0; i < 150 && second.Velocity == Vector3.zero; ++i)
        {
            drone.position += Vector3.forward * Time.fixedDeltaTime;
            stepB();
        }
        Require(Mathf.Abs(second.EstimatedArrival - 6f) < .04f, "early turning launch");
        Require(Mathf.Abs(second.Velocity.magnitude - 2f) < .001f, "fixed turning launch speed");
        for (int i = 1; i < Mathf.RoundToInt(5.5f / Time.fixedDeltaTime); ++i)
        {
            drone.position += Vector3.forward * Time.fixedDeltaTime;
            stepB();
        }
        Require(Mathf.Abs(second.collisionBox.bounds.center.x - 40f) < .1f,
            "turning forklift crosses 0.5 seconds early");
        checks.Add("early turning pass");
        // Preserve the original forklift forced-contact control with simultaneous arrivals.
        first.prediction.advanceSeconds = second.prediction.advanceSeconds = 0f;
        Vector3[] path = {
            new(30,3,80.5f), new(49.3f,3,80.5f), new(49.3f,3,90),
            new(46.3f,3,96.5f), new(48,3,96.5f), new(48,3,102.3f),
            new(47,3,103.5f), new(39.5f,3,126), new(37.1f,3,129.36f),
            new(34,3,129.5f), new(34,3,134)
        };
        foreach (float speed in new[] { .6f, 1.2f, 2f, 3f })
        {
            first.ResetTraffic();
            second.ResetTraffic();
            walker.transform.position = home;
            Callback(walker, "Awake")();
            walker.prediction.Reset();
            drone.position = path[0];
            bool a = false, b = false, w = false;
            for (int i = 1; i < path.Length; i++)
            {
                while (drone.position != path[i])
                {
                    drone.position = Vector3.MoveTowards(drone.position, path[i], speed * Time.fixedDeltaTime);
                    stepA(); stepB(); stepW();
                    if (walker.VelocityAt(drone.position).x < 0f && walker.transform.position.x > 25.01f)
                        Require(Mathf.Abs(walker.VelocityAt(drone.position).x + walker.walkingSpeed) < .001f, "fixed walking speed");
                    a |= first.Velocity.x > 0f && Contact(first.collisionBox);
                    b |= second.Velocity.x > 0f && Contact(second.collisionBox);
                    w |= Contact(flag);
                }
            }
            string result = $"Fixed replay {speed} m/s first={a} second={b} flag={w}";
            Debug.Log(result);
            // A replay without avoidance may touch the flag at this shorter lead.
            Require(a && b && walker.transform.position.x < home.x, result);
            foreach (var prediction in new[] {first.prediction, second.prediction, walker.prediction})
            {
                // At 3 m/s the first crossing is already less than eight seconds away.
                // Two position samples are needed to measure approach velocity.
                float expected = prediction.leadSeconds;
                if (prediction == walker.prediction)
                    expected = (home.x + walker.flag.position.x - walker.transform.position.x
                        - prediction.CrossingX) / walker.walkingSpeed + .5f;
                if (prediction == first.prediction)
                {
                    float distance = Vector3.Distance(path[0], path[1]) + first.collisionBox.bounds.center.z - path[1].z;
                    expected = Mathf.Min(expected, distance / speed - 2f * Time.fixedDeltaTime);
                }
                Require(Mathf.Abs(prediction.Eta - expected) < .05f, $"launch ETA {prediction.Eta} at {speed} m/s");
            }
            checks.Add(result);
        }
    }

    // Invoke managed callbacks directly: SendMessage asserts on non-ExecuteAlways
    // behaviours in Edit Mode. Production still uses Unity's normal lifecycle.
    static Action Callback(MonoBehaviour traffic, string method) =>
        (Action)traffic.GetType().GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic)
            .CreateDelegate(typeof(Action), traffic);

    static void Step(Action update, int count)
    {
        for (int i = 0; i < count; i++) update();
    }

    static void CheckVelocity(LocalVoxelCapture capture, Vector3 center, float expectedX, string label, float expectedY = 0f)
    {
        var grid = capture.Capture(center, null, 48);
        int x = Mathf.FloorToInt(center.x / LocalVoxelCapture.Resolution) - grid.origin[0];
        int y = Mathf.FloorToInt(center.z / LocalVoxelCapture.Resolution) - grid.origin[1];
        int z = Mathf.FloorToInt(center.y / LocalVoxelCapture.Resolution) - grid.origin[2];
        int index = (x * 48 + y) * LocalVoxelCapture.Height + z;
        var velocity = grid.velocities[grid.velocityIndices[index]];
        Require(grid.states[index] == 2 && velocity.valid && Mathf.Abs(velocity.x - expectedX) < .001f &&
            Mathf.Abs(velocity.y - expectedY) < .001f && velocity.z == 0f, label);
    }

    static void Require(bool condition, string label)
    {
        if (!condition) throw new InvalidOperationException("Forklift verification failed: " + label);
    }
}
