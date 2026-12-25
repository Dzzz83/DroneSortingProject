using UnityEngine;

// One committed crossing per delivery, timed to the flag at flight height.
public sealed class DoorCrossing : MonoBehaviour, IObstacleVelocity
{
    public WarehouseCourse course;
    public WarehouseCourseViews views;
    public Transform entrance;
    public Transform flag;
    [Min(.1f)] public float walkingSpeed = 1.5f;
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
                                      flag.position.z, walkingSpeed);
            if (!crossing) return;
        }
        Vector3 before = transform.position;
        transform.position = Vector3.MoveTowards(before, new Vector3(endX, start.y, start.z), prediction.LaunchSpeed * dt);
        velocity = (transform.position - before) / dt;
        if (velocity != Vector3.zero) Physics.SyncTransforms();
    }
}
