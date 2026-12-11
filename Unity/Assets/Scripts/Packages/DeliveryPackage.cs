using UnityEngine;

namespace DroneDelivery
{
    [RequireComponent(typeof(Rigidbody), typeof(BoxCollider))]
    public class DeliveryPackage : MonoBehaviour
    {
        public PackageHandling Owner { get; private set; }

        private Rigidbody body;
        private Transform originalParent;
        private bool originalGravity;
        private bool originalKinematic;
        private RigidbodyInterpolation originalInterpolation;
        private FixedJoint flightJoint;
        private bool physicalAttachment;

        private void Awake()
        {
            body = GetComponent<Rigidbody>();
        }

        public bool Attach(PackageHandling owner, Transform mount)
        {
            if (Owner != null || owner == null || mount == null)
                return false;
            if (!body)
                body = GetComponent<Rigidbody>();

            // Restore the package's original physics settings when it is released.
            originalParent = transform.parent;
            originalGravity = body.useGravity;
            originalKinematic = body.isKinematic;
            originalInterpolation = body.interpolation;
            var flight = owner.GetComponent<PhysicsFlightController>();
            if (flight != null && flight.Initialized)
            {
                if (body.isKinematic) return false;
                Physics.SyncTransforms();
                var packageBox = GetComponent<BoxCollider>();
                foreach (var solid in owner.GetComponentsInChildren<Collider>())
                {
                    if (!solid.enabled || solid.isTrigger || solid == flight.GripperContactRegion) continue;
                    if (Physics.ComputePenetration(packageBox, transform.position, transform.rotation,
                        solid, solid.transform.position, solid.transform.rotation, out _, out float depth) && depth > .002f)
                        return false;
                }
                physicalAttachment = true;
                // Both anchors identify the same actual capture point. No package pose snap.
                flightJoint = gameObject.AddComponent<FixedJoint>();
                flightJoint.autoConfigureConnectedAnchor = false;
                flightJoint.connectedBody = flight.Body;
                flightJoint.anchor = transform.InverseTransformPoint(mount.position);
                flightJoint.connectedAnchor = flight.transform.InverseTransformPoint(mount.position);
                flightJoint.enableCollision = false;
                body.solverIterations = 16;
                body.solverVelocityIterations = 8;
                body.collisionDetectionMode = CollisionDetectionMode.ContinuousDynamic;
                Owner = owner;
                return true;
            }
            physicalAttachment = false;
            body.interpolation = RigidbodyInterpolation.None;
            if (!body.isKinematic)
            {
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }
            body.isKinematic = true;
            body.useGravity = false;
            Owner = owner;
            transform.SetParent(mount, false);
            transform.localPosition = Vector3.zero;
            transform.localRotation = Quaternion.identity;
            return true;
        }

        public void Release() => Release(false);

        // Reset retires the constraint before either body is teleported. Deferred
        // destruction could otherwise let the old joint act in another physics tick.
        public void ReleaseForReset() => Release(true);

        private void Release(bool immediate)
        {
            if (Owner == null)
                return;

            if (physicalAttachment)
            {
                // The joint solver already supplies the package's point/angular velocity.
                // Detaching must preserve it; it is not another mass on the aircraft body.
                if (Application.isPlaying && !immediate) Destroy(flightJoint);
                else DestroyImmediate(flightJoint);
                flightJoint = null;
                Owner = null;
                physicalAttachment = false;
                return;
            }

            transform.SetParent(originalParent, true);
            // A ROS move and release can arrive before the next physics step.
            Physics.SyncTransforms();
            Owner = null;
            body.isKinematic = originalKinematic;
            body.useGravity = originalGravity;
            body.interpolation = originalInterpolation;
            if (!body.isKinematic)
            {
                body.linearVelocity = Vector3.zero;
                body.angularVelocity = Vector3.zero;
            }
        }
    }
}
