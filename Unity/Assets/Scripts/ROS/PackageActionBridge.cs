using System.Collections;
using DroneDelivery;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

public class PackageActionBridge : MonoBehaviour
{
    private ROSConnection ros;
    private PackageHandling packageHandling;
	private DroneHeadingVisual headingVisual; // visual heading data

    private string lastAction = "";
    private bool processingAction;

    public void ResetForTrial()
	{
		StopAllCoroutines();
		lastAction = "";
		processingAction = false;
		headingVisual?.ResetImmediate();
	}

    private void Start()
    {
        packageHandling =
            GetComponent<PackageHandling>();
		headingVisual = GetComponent<DroneHeadingVisual>();

        if (packageHandling == null)
        {
            Debug.LogError(
                "PackageActionBridge: PackageHandling " +
                "is missing from this drone."
            );

            enabled = false;
            return;
        }

        ros = ROSConnection.GetOrCreateInstance();

        ros.RegisterPublisher<StringMsg>(
            DroneRosTopics.PackageActionStatus
        );

        ros.Subscribe<StringMsg>(
            DroneRosTopics.PackageAction,
            OnPackageAction
        );

        Debug.Log(
            "PackageActionBridge ready with real package handling."
        );
    }

    private void OnPackageAction(StringMsg message)
    {
        if (!enabled) return;
        string action =
            message.data.Trim().ToUpperInvariant();

        // M3 clears the latched command after confirmation.
        if (string.IsNullOrEmpty(action))
        {
            lastAction = "";
            return;
        }

        if (processingAction || action == lastAction)
        {
            return;
        }

        lastAction = action;

        Debug.Log(
            "ROS package action received: " +
            action
        );

        if (action == "PICKUP")
        {
            StartCoroutine(HandlePickup());
        }
        else if (action == "DROP")
		{
			StartCoroutine(HandleDrop());
		}
        else
        {
            Debug.LogWarning(
                "Unknown package action: " +
                action
            );
        }
    }
	
	// Always align first and always release the lock in finally
    private IEnumerator HandlePickup()
	{
		processingAction = true;
		try
		{
			if (headingVisual != null)
				yield return headingVisual.AlignToRootAndWait();

			Debug.Log("Starting physical package pickup.");

			bool started = packageHandling.PickUpPackage();
			if (!started)
			{
				Debug.LogError("Pickup could not start. PackageHandling status: " + packageHandling.Status);
				yield break;
			}

			yield return new WaitUntil(() => !packageHandling.IsBusy);

			if (!packageHandling.HasPackage)
			{
				Debug.LogError("Pickup finished but no package was attached. Status: " + packageHandling.Status);
				yield break;
			}

			Debug.Log("Physical pickup completed.");
			PublishStatus("PICKUP_DONE");
		}
		finally
		{
			headingVisual?.ReleaseAlignmentLock();
			processingAction = false;
		}
	}

	// Always align first and always release the lock in finally
    private IEnumerator HandleDrop()
	{
		processingAction = true;
		try
		{
			if (headingVisual != null)
				yield return headingVisual.AlignToRootAndWait();

			Debug.Log("Starting physical package drop.");

			bool dropped = packageHandling.DropPackage();
			if (!dropped)
			{
				Debug.LogError("Drop failed. PackageHandling status: " + packageHandling.Status);
				yield break;
			}

			if (packageHandling.HasPackage)
			{
				Debug.LogError("Drop returned successfully but the drone still has a package.");
				yield break;
			}

			Debug.Log("Physical drop completed.");
			PublishStatus("DROP_DONE");
		}
		finally
		{
			headingVisual?.ReleaseAlignmentLock();
			processingAction = false;
		}
	}

    private void PublishStatus(string status)
    {
        ros.Publish(
            DroneRosTopics.PackageActionStatus,
            new StringMsg(status)
        );

        Debug.Log(
            "Unity package status sent: " +
            status
        );
    }

}
