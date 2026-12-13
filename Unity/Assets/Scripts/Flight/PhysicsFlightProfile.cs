using System;
using DroneDelivery;
using UnityEngine;

/// <summary>Explicit, session-only profile. Saved scenes and legacy defaults stay kinematic.</summary>
public static class PhysicsFlightProfile
{
    public static bool WarehouseHold
    {
        get
        {
            bool selected = Environment.GetEnvironmentVariable("DRONE_FLIGHT_PROFILE") == "warehouse_hold";
#if UNITY_EDITOR
            selected |= UnityEditor.SessionState.GetBool("Drone.WarehouseHold", false);
#endif
            return selected;
        }
    }

    public static bool WarehouseSelected
    {
        get
        {
            bool selected = Environment.GetEnvironmentVariable("DRONE_FLIGHT_PROFILE") == "physics_warehouse";
#if UNITY_EDITOR
            selected |= UnityEditor.SessionState.GetBool("Drone.PhysicsWarehouse", false);
#endif
            return selected || WarehouseHold;
        }
    }

    public static bool Selected
    {
        get
        {
            bool selected = Environment.GetEnvironmentVariable("DRONE_FLIGHT_PROFILE") == "physics_bench";
#if UNITY_EDITOR
            selected |= UnityEditor.SessionState.GetBool("Drone.PhysicsBench", false);
#endif
            return selected || WarehouseSelected;
        }
    }

    public static void Configure(GameObject drone)
    {
        if (drone.GetComponent<PhysicsFlightController>() != null) return;
        var course = drone.GetComponent<WarehouseCourse>();
        if (course == null) throw new InvalidOperationException("Physics flight requires the TwoWarehouseDelivery course.");
        foreach (var writer in drone.GetComponents<DroneCommandSubscriber>()) writer.enabled = false;
        var hardcoded = drone.GetComponent<HardcodedWarehouseFlight>();
        if (hardcoded != null) hardcoded.enabled = false;
        var settings = Resources.Load<FlightSettings>("ReferenceFlight");
        if (settings == null) throw new InvalidOperationException("ReferenceFlight settings asset missing.");
        settings.Validate();
        course.package.GetComponent<Rigidbody>().mass = settings.packageMass;
        if (!WarehouseSelected)
        {
            course.SetBenchStart(new Vector3(-200, 10, -200));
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
        var bridge = drone.AddComponent<PhysicsFlightBridge>();
        // Warehouse capture is passive until its movement-admission gate is implemented.
        bridge.enabled = !WarehouseSelected || WarehouseHold;
        if (WarehouseHold) drone.GetComponent<PackageActionBridge>().enabled = false;
        foreach (var views in UnityEngine.Object.FindObjectsByType<WarehouseCourseViews>(FindObjectsSortMode.None))
        { views.InitializeCamera(); views.SelectView(1); }
        Debug.Log(WarehouseSelected ? "PHYSICS_WAREHOUSE_READY saved scene; movement admission unverified" :
            "PHYSICS_BENCH_READY reference model; autonomous avoidance disabled");
    }
}
