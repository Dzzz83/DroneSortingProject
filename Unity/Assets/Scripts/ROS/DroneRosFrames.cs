using UnityEngine;

/// <summary>ROS world Z-up and body FLU conversions; Unity world uses Y-up.</summary>
public static class DroneRosFrames
{
    public static Vector3 FromRos(Vector3 value) => new Vector3(value.x, value.z, value.y);
    public static Vector3 ToRosWorld(Vector3 value) => FromRos(value);

    // Angular velocity is axial: reflecting Y/Z adds a minus sign.
    public static Vector3 ToRosAngular(Vector3 value) => -ToRosWorld(value);

    public static Quaternion ToRosBodyRotation(Quaternion rotation)
    {
        // Body forward=-Unity Z, left=Unity X, up=Unity Y. Convert the basis.
        return Quaternion.LookRotation(ToRosWorld(rotation * Vector3.up),
            ToRosWorld(rotation * Vector3.right));
    }
}
