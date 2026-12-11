using System;
using DroneDelivery;
using UnityEngine;

/// <summary>Explicit, session-only profile. Saved scenes and legacy defaults stay kinematic.</summary>
public static class PhysicsFlightProfile
{
    public static bool Selected
    {
        get
        {
            bool selected = Environment.GetEnvironmentVariable("DRONE_FLIGHT_PROFILE") == "physics_bench";
#if UNITY_EDITOR
            selected |= UnityEditor.SessionState.GetBool("Drone.PhysicsBench", false);
#endif
            return selected;
        }
    }

    public static void Configure(GameObject drone)
    {
        if (drone.GetComponent<PhysicsFlightController>() != null) return;
        var course = drone.GetComponent<WarehouseCourse>();
        if (course == null) throw new InvalidOperationException("physics_bench requires the TwoWarehouseDelivery course.");
        foreach (var writer in drone.GetComponents<DroneCommandSubscriber>()) writer.enabled = false;
        var hardcoded = drone.GetComponent<HardcodedWarehouseFlight>();
        if (hardcoded != null) hardcoded.enabled = false;
        var settings = Resources.Load<FlightSettings>("ReferenceFlight");
        if (settings == null) throw new InvalidOperationException("ReferenceFlight settings asset missing.");
        settings.Validate();
        if (course != null)
        {
            course.SetBenchStart(new Vector3(-200, 10, -200));
            course.package.GetComponent<Rigidbody>().mass = settings.packageMass;
            var floor = new GameObject("Physics bench floor");
            floor.transform.position = new Vector3(-200, -.1f, -200);
            var support = floor.AddComponent<BoxCollider>();
            support.size = new Vector3(80, .2f, 80);
            var supports = new Collider[course.packageSupports.Length + 1];
            Array.Copy(course.packageSupports, supports, course.packageSupports.Length);
            supports[supports.Length - 1] = support;
            course.packageSupports = supports;
        }
        var flight = drone.AddComponent<PhysicsFlightController>();
        flight.Initialize(settings);
        drone.AddComponent<PhysicsFlightBridge>();
        foreach (var views in UnityEngine.Object.FindObjectsByType<WarehouseCourseViews>(FindObjectsSortMode.None))
        { views.InitializeCamera(); views.SelectView(1); }
        Debug.Log("PHYSICS_BENCH_READY reference model; autonomous avoidance disabled");
    }
}
