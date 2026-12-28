using UnityEngine;

// One committed crossing per delivery, timed to the flag at flight height.
public sealed class DoorCrossing : MonoBehaviour, IObstacleVelocity
{
    public WarehouseCourse course;
    public WarehouseCourseViews views;
    public Transform entrance;
    public Transform flag;
    [Min(.1f)] public float walkingSpeed = 1.5f;
    [Min(0f)] public float fallbackRadius = 5f;
    [Tooltip("Continue past the mirrored doorway position before stopping, in metres.")]
    [Min(0f)] public float exitDistance;
    Vector3 start, velocity;
    int sequence;
    public CrossingPrediction prediction = new CrossingPrediction();
    bool crossing;
    Animator worker;
    Transform leftLeg, rightLeg;
    Quaternion leftRest, rightRest;

    public Vector3 VelocityAt(Vector3 point) => velocity;

    void Awake()
    {
        crossing = false;
        start = transform.position;
        sequence = course.ResetSequence;
        worker = GetComponentInChildren<Animator>();
        if (!worker || !worker.isHuman) return;
        // The supplied worker has a humanoid rig but no walking clip.
        worker.enabled = false;
        leftLeg = worker.GetBoneTransform(HumanBodyBones.LeftUpperLeg);
        rightLeg = worker.GetBoneTransform(HumanBodyBones.RightUpperLeg);
        leftRest = leftLeg.localRotation;
        rightRest = rightLeg.localRotation;
        PoseArm(HumanBodyBones.LeftUpperArm, HumanBodyBones.LeftLowerArm);
        PoseArm(HumanBodyBones.RightUpperArm, HumanBodyBones.RightLowerArm);
    }

    void PoseArm(HumanBodyBones upper, HumanBodyBones lower)
    {
        Transform arm = worker.GetBoneTransform(upper);
        Transform elbow = worker.GetBoneTransform(lower);
        Vector3 direction = Vector3.down + (arm.position.z > transform.position.z
            ? new Vector3(-.2f, 0, .32f) : Vector3.back * .15f);
        arm.rotation = Quaternion.FromToRotation(elbow.position - arm.position, direction) * arm.rotation;
    }

    void LateUpdate()
    {
        if (!leftLeg || !rightLeg) return;
        float stride = Mathf.Sin((start.x - transform.position.x) * 2f * Mathf.PI / 1.4f);
        float angle = 22f * stride * Mathf.Clamp01(velocity.magnitude / walkingSpeed);
        leftLeg.localRotation = leftRest;
        rightLeg.localRotation = rightRest;
        leftLeg.Rotate(Vector3.forward, angle, Space.World);
        rightLeg.Rotate(Vector3.forward, -angle, Space.World);
    }

    void FixedUpdate()
    {
        velocity = Vector3.zero;
        Transform drone = views.drone;
        if (sequence != course.ResetSequence)
        {
            sequence = course.ResetSequence;
            prediction.Reset();
            crossing = false;
            transform.position = start;
            Physics.SyncTransforms();
            return;
        }
        float dt = Time.fixedDeltaTime;
        float endX = 2f * entrance.position.x - start.x;
        if (!crossing)
        {
            crossing = prediction.Due(drone, dt, flag.position, endX + flag.position.x - start.x,
                                      flag.position.z, walkingSpeed, fixedSpeed: true);
            if (!crossing)
            {
                // A detour can point outside the predicted crossing even near the door.
                if (!float.IsPositiveInfinity(prediction.Eta)) return;
                Vector2 step = prediction.LastStep;
                if (step == Vector2.zero || drone.position.z >= flag.position.z) return;
                Vector3 gap = entrance.position - drone.position;
                Vector2 toDoor = new Vector2(gap.x, gap.z);
                if (toDoor.sqrMagnitude > fallbackRadius * fallbackRadius ||
                    (toDoor + step).sqrMagnitude <= toDoor.sqrMagnitude) return;
                crossing = true;
            }
        }
        Vector3 before = transform.position;
        // Keep walking through the exit even if the drone stops or changes course.
        float exitX = endX + Mathf.Sign(endX - start.x) * exitDistance;
        transform.position = Vector3.MoveTowards(before, new Vector3(exitX, start.y, start.z), walkingSpeed * dt);
        velocity = (transform.position - before) / dt;
        if (velocity != Vector3.zero) Physics.SyncTransforms();
    }
}
