using System;
using UnityEngine;

/// <summary>Reference aircraft assumptions, not measurements of a purchased drone.</summary>
[CreateAssetMenu(menuName = "Drone Delivery/Reference Flight Settings")]
public sealed class FlightSettings : ScriptableObject
{
    public float mass = 4f, packageMass = 1f;
    public Vector3 centerOfMass = Vector3.zero;
    public Vector3 inertia = new Vector3(1.6f, 2.4f, 1.6f);
    // Principal moments and their orientation in aircraft-local coordinates.
    public Quaternion inertiaRotation = Quaternion.identity;
    public Vector3 InertiaTimes(Vector3 vector)
    {
        Quaternion axes = inertiaRotation.normalized;
        return axes * Vector3.Scale(inertia, Quaternion.Inverse(axes) * vector);
    }
    public float YawInertia => InertiaTimes(Vector3.up).y;
    // Saved model's four propeller centres; signs denote reaction torque about +Y.
    public Vector3[] rotorPositions = {
        new Vector3(-.91f, .23f, .91f), new Vector3(.91f, .23f, .91f),
        new Vector3(.91f, .23f, -.91f), new Vector3(-.91f, .23f, -.91f) };
    public float[] rotorSigns = { 1, -1, 1, -1 };
    public float thrustCoefficient = .00003f, maximumMotorSpeed = 1000f;
    public float motorTimeConstant = .05f, torquePerThrust = .06f;
    public float linearDrag = .15f, angularDrag = .05f;
    public float horizontalSpeed = 2f, verticalSpeed = .5f;
    public float positionSpeed = .5f;
    public float horizontalAcceleration = 1f, verticalAcceleration = .5f;
    public float tiltDegrees = 15f, yawSpeedDegrees = 45f, yawAccelerationDegrees = 90f;
    public float positionGain = .9f, velocityGain = 2f, attitudeGain = 5f, rateGain = 12f;
    public float fixedStep = .005f;
    // Set by the analytic integrator check: PhysX does not supply free-body gyro torque.
    public bool supplyGyroscopicTerm = true;

    public float MaximumThrust => thrustCoefficient * maximumMotorSpeed * maximumMotorSpeed;

    public void Validate()
    {
        foreach (float value in new[] { mass, packageMass, inertia.x, inertia.y, inertia.z,
            thrustCoefficient, maximumMotorSpeed, motorTimeConstant, torquePerThrust,
            horizontalSpeed, verticalSpeed, positionSpeed, horizontalAcceleration, verticalAcceleration,
            tiltDegrees, yawSpeedDegrees, yawAccelerationDegrees, positionGain, velocityGain,
            attitudeGain, rateGain, fixedStep })
            if (!float.IsFinite(value) || value <= 0) throw new InvalidOperationException("Positive finite flight settings required.");
        float rotationNorm = Quaternion.Dot(inertiaRotation, inertiaRotation);
        if (!float.IsFinite(rotationNorm) || Mathf.Abs(rotationNorm - 1) > .001f ||
            !FlightMath.Finite(centerOfMass) || !float.IsFinite(linearDrag) || linearDrag < 0 ||
            !float.IsFinite(angularDrag) || angularDrag < 0 || fixedStep > .01f || tiltDegrees > 30 ||
            horizontalSpeed > 2 || verticalSpeed > .5f || positionSpeed > horizontalSpeed || yawSpeedDegrees > 45 ||
            inertia.x + inertia.y < inertia.z || inertia.x + inertia.z < inertia.y || inertia.y + inertia.z < inertia.x)
            throw new InvalidOperationException("Invalid inertia, drag, timing or bench limits.");
        if (rotorPositions == null || rotorSigns == null || rotorPositions.Length != 4 || rotorSigns.Length != 4)
            throw new InvalidOperationException("Reference bench requires four rotors.");
        for (int i = 0; i < 4; i++)
            if (!FlightMath.Finite(rotorPositions[i]) || Mathf.Abs(rotorSigns[i]) != 1)
                throw new InvalidOperationException("Invalid rotor geometry or reaction direction.");
        if (!float.IsFinite(MaximumThrust) || 4 * MaximumThrust < 2 * (mass + packageMass) * Physics.gravity.magnitude)
            throw new InvalidOperationException("Loaded thrust-to-weight must be at least two.");
        float determinant = FlightMath.Allocation(this).determinant;
        if (!float.IsFinite(determinant) || Mathf.Abs(determinant) < .00001f)
            throw new InvalidOperationException("Rotor allocation is singular.");
        Vector4 headroom = FlightMath.Allocation(this).inverse * new Vector4(2 * (mass + packageMass) * Physics.gravity.magnitude, 0, 0, 0);
        for (int i = 0; i < 4; i++)
            if (!float.IsFinite(headroom[i]) || headroom[i] <= 0 || headroom[i] > MaximumThrust)
                throw new InvalidOperationException("COM/rotor layout cannot support twice the loaded weight without motor clipping.");
    }
}
