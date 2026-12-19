using System.Collections;
using UnityEngine;

/// <summary>
/// Rotates DroneModel and Gripper (plus any attached package) to face horizontal
/// travel direction while keeping the root Drone transform fixed-heading for ROS
/// occupancy and envelope safety. Supports aligning back to root before pickup/drop.
/// </summary>
[DisallowMultipleComponent]
public class DroneHeadingVisual : MonoBehaviour
{
    [SerializeField] private Transform visualRoot;
    [SerializeField] private Transform gripperRoot;
    [SerializeField, Min(30f)] private float turnSpeedDegPerSec = 360f;
    [SerializeField, Min(0.05f)] private float alignmentToleranceDeg = 0.5f;

    private Vector3 lastPosition;
    private Quaternion currentLocalYaw = Quaternion.identity;
    private Quaternion targetLocalYaw = Quaternion.identity;
    private bool alignmentLocked;

    private void Awake()
    {
        if (visualRoot == null)
            visualRoot = transform.Find("DroneModel");
        if (gripperRoot == null)
            gripperRoot = transform.Find("Gripper");

        lastPosition = transform.position;
        ApplyYaw(Quaternion.identity);
    }

    private void LateUpdate()
    {
        Vector3 worldDelta = transform.position - lastPosition;
        lastPosition = transform.position;

        if (!alignmentLocked)
        {
            // Ignore teleports (e.g., trial reset) and pure vertical motion.
            if (worldDelta.sqrMagnitude < 0.25f)
            {
                Vector3 localDelta = transform.InverseTransformDirection(worldDelta);
                localDelta.y = 0f;
                if (localDelta.sqrMagnitude > 1e-8f)
                {
                    // DroneModel's front (Forward sensor) points along local -Z.
                    targetLocalYaw = Quaternion.LookRotation(-localDelta.normalized, Vector3.up);
                }
            }
        }
        else
        {
            targetLocalYaw = Quaternion.identity;
        }

        if (currentLocalYaw != targetLocalYaw)
        {
            currentLocalYaw = Quaternion.RotateTowards(
                currentLocalYaw, targetLocalYaw, turnSpeedDegPerSec * Time.deltaTime);
            ApplyYaw(currentLocalYaw);
        }
    }

    /// <summary>
    /// Locks heading to the original root orientation and waits until DroneModel
    /// and Gripper are squared up before grasping or releasing a package.
    /// </summary>
    public IEnumerator AlignToRootAndWait()
    {
        alignmentLocked = true;
        targetLocalYaw = Quaternion.identity;

        while (Quaternion.Angle(currentLocalYaw, Quaternion.identity) > alignmentToleranceDeg)
        {
            yield return null;
        }

        currentLocalYaw = Quaternion.identity;
        ApplyYaw(Quaternion.identity);
        Physics.SyncTransforms();
    }

    /// <summary>Re-enables automatic flight-direction facing after pickup/drop finishes.</summary>
    public void ReleaseAlignmentLock()
    {
        alignmentLocked = false;
        lastPosition = transform.position;
    }

    /// <summary>Immediately snaps back to root heading on trial reset.</summary>
    public void ResetImmediate()
    {
        alignmentLocked = false;
        currentLocalYaw = Quaternion.identity;
        targetLocalYaw = Quaternion.identity;
        lastPosition = transform.position;
        ApplyYaw(Quaternion.identity);
        Physics.SyncTransforms();
    }

    private void ApplyYaw(Quaternion localYaw)
    {
        if (visualRoot != null)
            visualRoot.localRotation = localYaw;
        if (gripperRoot != null)
            gripperRoot.localRotation = localYaw;
    }
}