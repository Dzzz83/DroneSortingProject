using System;
using DroneDelivery;
using UnityEngine;

/// <summary>Force-driven flight in Unity local axes (+Y thrust, -Z calibrated forward).</summary>
[DisallowMultipleComponent, RequireComponent(typeof(Rigidbody))]
public sealed class PhysicsFlightController : MonoBehaviour
{
    [SerializeField] FlightSettings flightSettings;
    public FlightSettings Settings => flightSettings;
    public Rigidbody Body { get; private set; }
    public string State { get; private set; } = "INITIALIZING";
    public string Reason { get; private set; } = "initial";
    public string Mode { get; private set; } = "HOLD";
    public Vector3 Target { get; private set; }
    public Vector3 Heading { get; private set; }
    public float[] MotorSpeeds { get; } = new float[4];
    public float SaturationSeconds { get; private set; }
    public bool YawAccelerationLimited { get; private set; }
    public bool Stopped => State == "HOVER_READY" && settled >= .5f;
    public bool Initialized { get; private set; }
    public bool ManualStepping { get; set; }
    public BoxCollider GripperContactRegion { get; private set; }
    Matrix4x4 allocationInverse;
    Vector3 velocityTarget;
    float settled;
    float previousFixedStep;
    float previousTimeScale;
    double stopStarted;
    PackageHandling handling;
    FlightContactObserver contacts;

    public void Initialize(FlightSettings settings)
    {
        if (Initialized) throw new InvalidOperationException("Flight controller is already initialized.");
        Body = GetComponent<Rigidbody>();
        // Keep unsupported/partially configured geometry inert if setup fails.
        Body.isKinematic = true;
        Body.useGravity = false;
        settings.Validate();
        if (GetComponentsInChildren<Rigidbody>().Length != 1 ||
            (transform.lossyScale - Vector3.one).sqrMagnitude > .000001f)
            throw new InvalidOperationException("Flight requires a unit-scale root and no nested rigid bodies.");
        flightSettings = settings;
        Body.mass = settings.mass;
        Body.centerOfMass = settings.centerOfMass;
        Body.inertiaTensorRotation = settings.inertiaRotation;
        Body.inertiaTensor = settings.inertia;
        Body.linearDamping = Body.angularDamping = 0;
        Body.maxAngularVelocity = 4;
        Body.solverIterations = 16;
        Body.solverVelocityIterations = 8;
        Body.interpolation = RigidbodyInterpolation.Interpolate;
        allocationInverse = FlightMath.Allocation(settings).inverse;
        handling = GetComponent<PackageHandling>();
        FlightGeometry.AddRotorRegions(transform, settings);
        RestoreMassProperties();
        GripperContactRegion = FlightGeometry.AddFittingRegions(transform, handling);
        RestoreMassProperties();
        foreach (var rotor in GetComponentsInChildren<DeliveryRotor>())
        {
            int closest = FlightGeometry.MatchRotor(transform, rotor, settings);
            rotor.ConfigurePhysics(this, closest);
        }
        contacts = new FlightContactObserver(this);
        previousFixedStep = Time.fixedDeltaTime;
        previousTimeScale = Time.timeScale;
        Time.fixedDeltaTime = settings.fixedStep;
        Time.timeScale = 1;
        Body.isKinematic = false;
        Body.useGravity = true;
        Body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
        Initialized = true;
        ResetFlight();
    }

    void RestoreMassProperties()
    {
        // Creating colliders can make PhysX recalculate the declared model.
        Body.centerOfMass = Settings.centerOfMass;
        Body.inertiaTensorRotation = Settings.inertiaRotation;
        Body.inertiaTensor = Settings.inertia;
    }

    // Explicit fixture initialization only. Changing an airborne/attached model
    // would invalidate dynamics, approvals and the existing force allocation.
    public void ConfigureStudyModel(FlightSettings settings)
    {
        if (!Initialized || State != "INITIALIZING" || Mode != "HOLD" ||
            (handling != null && handling.HasPackage) || Body.linearVelocity.magnitude > .05f)
            throw new InvalidOperationException("Study model requires unloaded trial initialization.");
        settings.Validate();
        flightSettings = settings;
        allocationInverse = FlightMath.Allocation(settings).inverse;
        Body.mass = settings.mass;
        RestoreMassProperties();
        ResetFlight();
    }

    public void ResetFlight()
    {
        // Explicit reset may follow a transform teleport before PhysX synchronizes.
        Body.position = transform.position;
        Body.rotation = transform.rotation;
        Physics.SyncTransforms();
        Body.linearVelocity = Body.angularVelocity = Vector3.zero;
        Target = Body.position;
        CaptureHeadingReference();
        settled = SaturationSeconds = 0;
        YawAccelerationLimited = false;
        Mode = "HOLD";
        State = "INITIALIZING";
        Reason = "reset";
        stopStarted = DroneTelemetryPublisher.UtcSeconds();
        // Explicit initialization only: start at hover RPM instead of dropping during spool-up.
        for (int i = 0; i < 4; i++) MotorSpeeds[i] = Mathf.Sqrt(Body.mass * Physics.gravity.magnitude / (4 * Settings.thrustCoefficient));
        contacts?.Reset();
        GetComponent<PhysicsFlightBridge>()?.ResetProtocol();
    }

    public bool SetIntent(string mode, Vector3 target, Vector3 velocity, Vector3 heading)
    {
        if (!Initialized || State == "FAULT" || !FlightMath.Finite(target) || !FlightMath.Finite(velocity) ||
            !FlightMath.Finite(heading) || Mathf.Abs(heading.y) > .0001f || Mathf.Abs(heading.magnitude - 1) > .001f) return false;
        if (mode == "HOLD") { Brake("requested_stop"); return true; }
        if (mode == "YAW" && (!Stopped || Body.linearVelocity.magnitude > .05f)) return false;
        if (mode == "YAW") target = Target;
        if (mode != "POSITION" && mode != "VELOCITY" && mode != "YAW") return false;
        Mode = mode;
        Target = target;
        velocityTarget = velocity;
        Heading = heading.normalized;
        State = "TRACKING";
        settled = 0;
        return true;
    }

    public void Brake(string reason)
    {
        if (State == "FAULT" || State == "BRAKING" || (Mode == "HOLD" && State == "HOVER_READY")) return;
        // Reserve a physical stopping corridor; this prediction is not planner approval.
        Vector3 velocity = Body.linearVelocity;
        Vector3 horizontal = Vector3.ProjectOnPlane(velocity, Vector3.up);
        Target = Body.position + horizontal * horizontal.magnitude / (2 * Settings.horizontalAcceleration)
            + Vector3.up * velocity.y * Mathf.Abs(velocity.y) / (2 * Settings.verticalAcceleration);
        CaptureHeadingReference();
        Mode = "HOLD";
        State = "BRAKING";
        Reason = reason;
        settled = 0;
        stopStarted = DroneTelemetryPublisher.UtcSeconds();
    }

    void CaptureHeadingReference()
    {
        // Reference only: actual angular momentum is removed by motor torque.
        Heading = Vector3.ProjectOnPlane(Body.rotation * Vector3.back, Vector3.up).normalized;
    }

    float AvailableYawTorque(float collective)
    {
        Vector4 baseline = allocationInverse * new Vector4(collective, 0, 0, 0);
        Vector4 yawDifferential = allocationInverse * new Vector4(0, 0, 1, 0);
        float torqueBudget = float.PositiveInfinity;
        for (int i = 0; i < 4; i++)
        {
            float coefficient = Mathf.Abs(yawDifferential[i]);
            if (coefficient < 1e-8f) continue;
            // Both torque signs must fit. Reserve 20% for roll/pitch corrections;
            // final allocation and its saturation monitor still enforce motor bounds.
            float room = Mathf.Max(0, Mathf.Min(baseline[i], Settings.MaximumThrust - baseline[i]));
            torqueBudget = Mathf.Min(torqueBudget, room / coefficient);
        }
        return Mathf.Min(Settings.yawAccelerationDegrees * Mathf.Deg2Rad * Settings.YawInertia,
            .8f * torqueBudget);
    }

    static float InertiaAboutWorldYaw(Rigidbody body)
    {
        Vector3 axis = Quaternion.Inverse(body.rotation * body.inertiaTensorRotation) * Vector3.up;
        return Vector3.Dot(Vector3.Scale(axis, axis), body.inertiaTensor);
    }

    float EffectiveYawInertia()
    {
        float inertia = InertiaAboutWorldYaw(Body);
        if (handling == null || !handling.HasPackage) return inertia;
        var payload = handling.HeldPackage.GetComponent<Rigidbody>();
        Vector3 separation = Vector3.ProjectOnPlane(payload.worldCenterOfMass - Body.worldCenterOfMass, Vector3.up);
        // Parallel-axis terms about the joint system's combined COM. The load
        // remains a separate PhysX body; this only predicts achievable yaw braking.
        float reducedMass = Body.mass * payload.mass / (Body.mass + payload.mass);
        return inertia + InertiaAboutWorldYaw(payload) + reducedMass * separation.sqrMagnitude;
    }

    float DesiredYawRate(float availableTorque)
    {
        Vector3 forward = Vector3.ProjectOnPlane(Body.rotation * Vector3.back, Vector3.up).normalized;
        float error = Vector3.SignedAngle(forward, Heading, Vector3.up) * Mathf.Deg2Rad;
        float acceleration = availableTorque / EffectiveYawInertia();
        // Allow for motor response and the rate loop before assuming full braking.
        // Solve distance = speed * lag + speed^2 / (2 * acceleration).
        float lag = Settings.motorTimeConstant + 1 / Settings.rateGain;
        float lagVelocity = acceleration * lag;
        float brakingSpeed = Mathf.Sqrt(lagVelocity * lagVelocity + 2 * acceleration * Mathf.Abs(error)) - lagVelocity;
        float speed = Mathf.Min(.9f * Settings.yawSpeedDegrees * Mathf.Deg2Rad,
            Mathf.Min(2 * Mathf.Abs(error), brakingSpeed));
        return Mathf.Sign(error) * speed;
    }

    public void Fault(string reason)
    {
        if (State == "FAULT") return;
        Brake(reason);
        State = "FAULT";
        Reason = reason;
        // Stabilization continues. A failure is never disguised as a successful freeze.
    }

    void FixedUpdate()
    {
        if (!Initialized || ManualStepping) return;
        double now = DroneTelemetryPublisher.UtcSeconds();
        GetComponent<PhysicsFlightBridge>()?.CheckAuthorization(now);
        Step(Time.fixedDeltaTime, now);
    }

    public void Step(float dt, double wallNow)
    {
        if (!FlightMath.Finite(Body.position) || !FlightMath.Finite(Body.linearVelocity) || !FlightMath.Finite(Body.angularVelocity))
        { Fault("nonfinite_state"); return; }
        contacts.Check();
        Vector3 desiredVelocity = Mode == "VELOCITY" && State == "TRACKING"
            ? velocityTarget : Settings.positionGain * (Target - Body.position);
        float speedLimit = Mode == "POSITION" ? Settings.positionSpeed : Settings.horizontalSpeed;
        Vector3 horizontal = Vector3.ClampMagnitude(Vector3.ProjectOnPlane(desiredVelocity, Vector3.up), speedLimit);
        desiredVelocity = horizontal + Vector3.up * Mathf.Clamp(desiredVelocity.y, -Settings.verticalSpeed, Settings.verticalSpeed);
        Vector3 acceleration = Settings.velocityGain * (desiredVelocity - Body.linearVelocity);
        horizontal = Vector3.ClampMagnitude(Vector3.ProjectOnPlane(acceleration, Vector3.up), Settings.horizontalAcceleration);
        acceleration = horizontal + Vector3.up * Mathf.Clamp(acceleration.y, -Settings.verticalAcceleration, Settings.verticalAcceleration);
        Vector3 thrustAcceleration = acceleration - Physics.gravity;
        Vector3 desiredUp = Vector3.RotateTowards(Vector3.up, thrustAcceleration.normalized,
            Settings.tiltDegrees * Mathf.Deg2Rad, 0);
        Vector3 forward = -Heading;
        Quaternion desiredRotation = Quaternion.LookRotation(Vector3.ProjectOnPlane(forward, desiredUp), desiredUp);
        Quaternion error = desiredRotation * Quaternion.Inverse(Body.rotation);
        if (error.w < 0) error = new Quaternion(-error.x, -error.y, -error.z, -error.w);
        // atan2 retains small-angle information when float quaternion.w rounds
        // to one; acos/ToAngleAxis introduced a timestep-dependent tracking deadband.
        Vector3 rotationVector = new Vector3(error.x, error.y, error.z);
        float vectorLength = rotationVector.magnitude;
        float angleRadians = 2 * Mathf.Atan2(vectorLength, error.w);
        Vector3 worldRate = vectorLength > 1e-8f
            ? rotationVector * (angleRadians / vectorLength * Settings.attitudeGain) : Vector3.zero;
        float totalMass = Body.mass + (handling != null && handling.HasPackage ? handling.HeldPackage.GetComponent<Rigidbody>().mass : 0);
        Vector3 bodyUp = Body.rotation * Vector3.up;
        float collective = totalMass * Mathf.Max(0, Vector3.Dot(thrustAcceleration, bodyUp));
        float availableYawTorque = AvailableYawTorque(collective);
        worldRate.y = DesiredYawRate(availableYawTorque);
        // HOLD brakes angular rate instead of pursuing a stale turning reference.
        // Capture the resulting physical heading only after measured settling.
        if (Mode == "HOLD" && State == "BRAKING") worldRate.y = 0;
        Vector3 desiredRate = Quaternion.Inverse(Body.rotation) * Vector3.ClampMagnitude(worldRate, 2);
        Vector3 bodyRate = Quaternion.Inverse(Body.rotation) * Body.angularVelocity;
        float maximumYawRateError = availableYawTorque / (Settings.YawInertia * Settings.rateGain);
        float limitedYawRate = Mathf.Clamp(desiredRate.y, bodyRate.y - maximumYawRateError, bodyRate.y + maximumYawRateError);
        YawAccelerationLimited = Mathf.Abs(limitedYawRate - desiredRate.y) > 1e-6f;
        desiredRate.y = limitedYawRate;
        Vector3 torque = FlightMath.RateTorque(desiredRate, bodyRate, Settings);
        Vector4 motorThrusts = FlightMath.Allocate(allocationInverse, collective, torque, Settings.MaximumThrust, out float torqueScale);
        bool saturated = torqueScale < .999f || collective > 4 * Settings.MaximumThrust;
        for (int i = 0; i < 4; i++)
        {
            saturated |= motorThrusts[i] < 0 || motorThrusts[i] > Settings.MaximumThrust;
            MotorSpeeds[i] = FlightMath.MotorStep(MotorSpeeds[i], motorThrusts[i], Settings, dt);
            float thrust = Settings.thrustCoefficient * MotorSpeeds[i] * MotorSpeeds[i];
            Body.AddForceAtPosition(bodyUp * thrust, Body.position + Body.rotation * Settings.rotorPositions[i]);
            Body.AddRelativeTorque(Vector3.up * Settings.rotorSigns[i] * Settings.torquePerThrust * thrust);
        }
        // The analytic fixture establishes whether PhysX supplies this Euler term.
        if (Settings.supplyGyroscopicTerm)
            Body.AddRelativeTorque(-Vector3.Cross(bodyRate, Settings.InertiaTimes(bodyRate)));
        Body.AddForce(-Settings.linearDrag * Body.linearVelocity);
        Body.AddTorque(-Settings.angularDrag * Body.angularVelocity);
        SaturationSeconds = saturated ? SaturationSeconds + dt : 0;
        if (SaturationSeconds > 1) Fault("sustained_motor_saturation");
        if (Vector3.Angle(bodyUp, Vector3.up) > 30) Fault("attitude_limit");
        bool slow = Body.linearVelocity.magnitude <= .05f && Body.angularVelocity.magnitude <= 2 * Mathf.Deg2Rad;
        settled = slow ? settled + dt : 0;
        if (State == "HOVER_READY" && !slow)
        {
            State = "BRAKING";
            stopStarted = wallNow;
        }
        if (State != "FAULT" && Mode == "HOLD" && settled >= .5f)
        {
            if (State == "BRAKING") CaptureHeadingReference();
            State = "HOVER_READY";
        }
        if ((State == "BRAKING" || State == "INITIALIZING") && wallNow - stopStarted > 5) Fault("stop_timeout");
    }

    void OnCollisionEnter(Collision collision)
    {
        bool captureOnly = collision.contactCount > 0 && contacts != null;
        for (int i = 0; i < collision.contactCount; i++)
            captureOnly &= contacts != null && contacts.IsCaptureContact(collision.GetContact(i).thisCollider, collision.collider);
        if (captureOnly) return;
        Fault("contact:" + collision.collider.name);
    }

    void OnDestroy()
    {
        contacts?.Reset();
        if (Initialized) { Time.fixedDeltaTime = previousFixedStep; Time.timeScale = previousTimeScale; }
    }
}
