using UnityEngine;

/// <summary>Flightmare-derived motor, allocation and rate calculations; see ThirdParty/Flightmare.</summary>
public static class FlightMath
{
    public static bool Finite(Vector3 v) => float.IsFinite(v.x) && float.IsFinite(v.y) && float.IsFinite(v.z);
    public static Matrix4x4 Allocation(FlightSettings settings)
    {
        var matrix = new Matrix4x4();
        for (int i = 0; i < 4; i++)
        {
            Vector3 torque = Vector3.Cross(settings.rotorPositions[i] - settings.centerOfMass, Vector3.up);
            matrix.SetColumn(i, new Vector4(1, torque.x, settings.rotorSigns[i] * settings.torquePerThrust, torque.z));
        }
        return matrix;
    }

    // Flightmare uses a quadratic polynomial. This reference aircraft assumes b=c=0.
    public static float MotorStep(float speed, float desiredThrust, FlightSettings settings, float dt)
    {
        float target = Mathf.Sqrt(Mathf.Clamp(desiredThrust, 0, settings.MaximumThrust) / settings.thrustCoefficient);
        float decay = Mathf.Exp(-dt / settings.motorTimeConstant);
        return decay * speed + (1 - decay) * target;
    }

    public static Vector3 RateTorque(Vector3 desiredRate, Vector3 rate, Vector3 inertia, float gain)
        => Vector3.Scale(inertia, gain * (desiredRate - rate)) + Vector3.Cross(rate, Vector3.Scale(inertia, rate));

    public static Vector3 RateTorque(Vector3 desiredRate, Vector3 rate, FlightSettings settings)
        => settings.InertiaTimes(settings.rateGain * (desiredRate - rate)) +
            Vector3.Cross(rate, settings.InertiaTimes(rate));

    // Preserve collective thrust when torque is infeasible. Independent motor
    // clipping would inject vertical acceleration during a large yaw request.
    public static Vector4 Allocate(Matrix4x4 inverse, float collective, Vector3 torque, float maximum, out float authorityScale)
    {
        Vector4 baseline = inverse * new Vector4(Mathf.Max(0, collective), 0, 0, 0);
        float collectiveScale = 1;
        for (int i = 0; i < 4; i++)
            if (baseline[i] > maximum) collectiveScale = Mathf.Min(collectiveScale, maximum / baseline[i]);
        baseline *= collectiveScale;
        Vector4 differential = inverse * new Vector4(0, torque.x, torque.y, torque.z);
        float torqueScale = 1;
        for (int i = 0; i < 4; i++)
        {
            if (differential[i] > 0) torqueScale = Mathf.Min(torqueScale, (maximum - baseline[i]) / differential[i]);
            if (differential[i] < 0) torqueScale = Mathf.Min(torqueScale, -baseline[i] / differential[i]);
        }
        authorityScale = Mathf.Min(collectiveScale, torqueScale);
        return baseline + differential * torqueScale;
    }
}
