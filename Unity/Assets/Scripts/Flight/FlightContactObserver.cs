using System.Collections.Generic;
using DroneDelivery;
using UnityEngine;

/// <summary>Conservative swept boxes cover translation and intermediate rotation, including the load.</summary>
public sealed class FlightContactObserver
{
    readonly PhysicsFlightController flight;
    readonly Dictionary<BoxCollider, Pose> previous = new Dictionary<BoxCollider, Pose>();
    readonly HashSet<Collider> captureContacts = new HashSet<Collider>();
    public FlightContactObserver(PhysicsFlightController flight) { this.flight = flight; }
    public void Reset()
    {
        previous.Clear();
        foreach (var other in captureContacts)
            if (other != null && flight.GripperContactRegion != null) Physics.IgnoreCollision(flight.GripperContactRegion, other, false);
        captureContacts.Clear();
    }

    public bool IsCaptureContact(Collider source, Collider other)
    {
        if (source == null || source != flight.GripperContactRegion) return false;
        var package = other.GetComponentInParent<DeliveryPackage>();
        var handling = flight.GetComponent<PackageHandling>();
        return package != null && handling != null && (package.Owner == handling ||
            (package.Owner == null && Vector3.Distance(package.GetComponent<Rigidbody>().position,
                flight.Body.position + flight.Body.rotation * handling.transform.InverseTransformPoint(handling.packageMount.position)) <= handling.pickupRadius));
    }

    public void Check()
    {
        foreach (var other in new List<Collider>(captureContacts))
            if (other == null || !IsCaptureContact(flight.GripperContactRegion, other))
            {
                if (other != null) Physics.IgnoreCollision(flight.GripperContactRegion, other, false);
                captureContacts.Remove(other);
            }
        var boxes = new List<BoxCollider>(flight.GetComponentsInChildren<BoxCollider>());
        var handling = flight.GetComponent<PackageHandling>();
        if (handling != null && handling.HasPackage) boxes.AddRange(handling.HeldPackage.GetComponentsInChildren<BoxCollider>());
        foreach (BoxCollider box in boxes)
        {
            if (!box.enabled || box.isTrigger) continue;
            Rigidbody body = box.attachedRigidbody;
            if (body == null) { flight.Fault("missing_collider_body"); continue; }
            // Render interpolation may lag a physics step. Recover local geometry,
            // then apply the actual body pose for this simulation tick.
            Vector3 localCenter = body.transform.InverseTransformPoint(box.transform.TransformPoint(box.center));
            Vector3 center = body.position + body.rotation * localCenter;
            Quaternion rotation = body.rotation * Quaternion.Inverse(body.transform.rotation) * box.transform.rotation;
            Vector3 half = Vector3.Scale(box.size * .5f, box.transform.lossyScale);
            if (previous.TryGetValue(box, out Pose old))
            {
                float angle = Quaternion.Angle(old.rotation, rotation);
                // Bound both the corner rotation and the centre's arc about the root.
                // At the bench timestep this is a small conservative enlargement; a
                // large discontinuity deliberately fails rather than skipping the arc.
                float radius = Vector3.Distance(center, flight.Body.position) + half.magnitude;
                float margin = 2 * radius * Mathf.Sin(angle * Mathf.Deg2Rad * .5f);
                CheckVolume(box, old.position, half + Vector3.one * margin, old.rotation, center - old.position);
            }
            CheckVolume(box, center, half, rotation, Vector3.zero);
            previous[box] = new Pose(center, rotation);
        }
    }

    void CheckVolume(BoxCollider source, Vector3 center, Vector3 half, Quaternion rotation, Vector3 displacement)
    {
        foreach (Collider other in Physics.OverlapBox(center, half, rotation, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
            Record(source, other);
        if (displacement.sqrMagnitude > 1e-12f)
            foreach (RaycastHit hit in Physics.BoxCastAll(center, half, displacement.normalized, rotation,
                displacement.magnitude, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore)) Record(source, hit.collider);
    }

    void Record(Collider source, Collider other)
    {
        if (IsCaptureContact(source, other))
        {
            Physics.IgnoreCollision(source, other, true);
            captureContacts.Add(other);
            return;
        }
        if (other.transform.IsChildOf(flight.transform)) return;
        var package = other.GetComponentInParent<DeliveryPackage>();
        if (package != null && package.Owner == flight.GetComponent<PackageHandling>()) return;
        flight.Fault("swept_contact:" + other.name);
    }
}
