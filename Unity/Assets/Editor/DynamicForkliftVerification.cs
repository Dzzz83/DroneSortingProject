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
        Require(traffic.travel == new Vector3(-10f, 0f, 0f) && traffic.forkliftSpeed == 1.5f &&
            traffic.holdSeconds == 5f, "saved crossing settings");
        Require(!traffic.collisionBox.isTrigger && !traffic.gameObject.isStatic,
            "moving solid collider is not static");
        string original = UnityEngine.SceneManagement.SceneManager.GetActiveScene().path;
        float originalStep = Time.fixedDeltaTime;
        var checks = new List<string> { "saved scene wiring and crossing settings" };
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
            drone.transform.position = new Vector3(0f, 2.8f, -10f);
            var course = new GameObject("Course").AddComponent<WarehouseCourse>();
            var views = new GameObject("Views").AddComponent<WarehouseCourseViews>();
            views.drone = drone.transform;
            traffic = box.AddComponent<DynamicForklift>();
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
                if (traffic.Velocity.x < -1f && !outbound)
                {
                    outbound = true;
                    Require(drone.transform.position.z < 0f, "crossing triggers before arrival");
                    CheckVelocity(capture, box.transform.position, -1.5f, "outbound sensor velocity");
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
                    CheckVelocity(capture, box.transform.position, 1.5f, "return sensor velocity");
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
            drone.transform.position = new Vector3(0f, 2.8f, -1.5f);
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
            Require(traffic.Velocity == Vector3.zero, "missing target clears stale velocity");
            views.drone = drone.transform;
            traffic.mode = DynamicForklift.TrafficMode.Parked;
            Step(update, 1);
            Require(box.transform.position == start && traffic.Velocity == Vector3.zero,
                "parked mode restores rest");
            checks.Add("reset, rearm, disabled, missing-target and parked boundaries");
            // Reuse the fixture for a second direction. It must publish ROS Y
            // velocity (Unity Z), finish at its endpoint and reset to its start.
            traffic.mode = DynamicForklift.TrafficMode.Approach;
            traffic.travel = new Vector3(0f, 0f, -19f);
            traffic.forkliftSpeed = 1.5f;
            traffic.reactionLead = 14f;
            traffic.maximumTriggerDistance = 20f;
            traffic.minimumTriggerDistance = 9f;
            traffic.stopAtEnd = true;
            traffic.ResetTraffic();
            drone.transform.position = new Vector3(0f, 2.8f, -8.5f);
            Step(update, 3);
            Require(traffic.Velocity == Vector3.zero, "stationary drone does not trigger longitudinal traffic");
            drone.transform.position += Vector3.forward * .012f;
            Step(update, 1);
            Require(traffic.Velocity.z < -1f, "longitudinal approach triggers before arrival");
            CheckVelocity(capture, box.transform.position, 0f, "longitudinal ROS Y velocity", -1.5f);
            CheckVelocity(capture, stationary.transform.position, 0f, "static sibling remains zero");
            Step(update, 900);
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

    // Invoke managed callbacks directly: SendMessage asserts on non-ExecuteAlways
    // behaviours in Edit Mode. Production still uses Unity's normal lifecycle.
    static Action Callback(DynamicForklift traffic, string method) =>
        (Action)typeof(DynamicForklift).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic)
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
