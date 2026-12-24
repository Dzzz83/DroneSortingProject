using UnityEngine;

// One crossing per delivery. Match the approaching drone until the flag
// reaches the door centre, then finish walking clear of the entrance.
public sealed class DoorCrossing : MonoBehaviour, IObstacleVelocity
{
    public WarehouseCourse course;
    public WarehouseCourseViews views;
    public Transform entrance;
    public Transform flag;
    [Min(.1f)] public float walkingSpeed = 1.5f;
    Vector3 start, velocity;
    int sequence;
    float lastZ;
    Transform tracked;
    bool crossing;
    Animator worker;
    Transform leftLeg, rightLeg;
    Quaternion leftRest, rightRest;

    public Vector3 VelocityAt(Vector3 point) => velocity;

    void Awake()
    {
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
        if (sequence != course.ResetSequence || tracked != drone)
        {
            sequence = course.ResetSequence;
            tracked = drone;
            crossing = false;
            transform.position = start;
            Physics.SyncTransforms();
            if (drone) lastZ = drone.position.z;
            return;
        }
        if (!drone || !drone.gameObject.activeInHierarchy) return;

        float dt = Time.fixedDeltaTime;
        float advance = drone.position.z - lastZ;
        lastZ = drone.position.z;
        if (Mathf.Abs(advance) > 1f) return; // recovery teleport

        float distance = flag.position.z - lastZ;
        float remaining = flag.position.x - entrance.position.x;
        float speed = walkingSpeed;
        if (remaining > 0f && distance > 0f && advance > .0001f)
        {
            float required = remaining * (advance / dt) / distance;
            if (required >= walkingSpeed) crossing = true;
            // Limit corrections so slowing down can let the worker pass.
            speed = Mathf.Clamp(required, .7f * walkingSpeed, 1.5f * walkingSpeed);
        }
        if (!crossing) return;

        Vector3 before = transform.position;
        float endX = 2f * entrance.position.x - start.x;
        transform.position = Vector3.MoveTowards(before, new Vector3(endX, start.y, start.z), speed * dt);
        velocity = (transform.position - before) / dt;
        if (velocity != Vector3.zero) Physics.SyncTransforms();
    }
}
