using System;
using DroneDelivery;
using Unity.Collections;
using UnityEngine;

/// <summary>Sparse calibrated range measurements of the simulated solid surfaces.</summary>
public static class PhysicsObstacleDepth
{
    // Unmeasured pixels stay NaN. ROS samples this grid without interpolation.
    public const int PixelStride = 8;

    public static void Measure(RgbDepthFrame frame, Camera camera, Transform drone, int pixelOffset = 0)
    {
        if (pixelOffset != 0 && pixelOffset != PixelStride / 2)
            throw new ArgumentOutOfRangeException(nameof(pixelOffset));
        var ownColliders = drone.GetComponentsInChildren<Collider>();
        var enabled = new bool[ownColliders.Length];
        NativeArray<RaycastCommand> commands = default;
        NativeArray<RaycastHit> hits = default;
        try
        {
            // Ignore only the drone itself, preserving attached-package occlusion.
            // No physics step occurs during this synchronous acquisition.
            for (int i = 0; i < ownColliders.Length; i++)
            {
                enabled[i] = ownColliders[i].enabled;
                if (ownColliders[i].GetComponentInParent<DeliveryPackage>() == null)
                    ownColliders[i].enabled = false;
            }
            Physics.SyncTransforms();
            Array.Fill(frame.DepthMetres, float.NaN);
            // Unity raycasts do not return the solid containing their origin.
            if (Physics.OverlapSphere(frame.CameraPosition, .001f, Physics.DefaultRaycastLayers,
                    QueryTriggerInteraction.Ignore).Length != 0) return;
            float fy = frame.Height / (2f * Mathf.Tan(camera.fieldOfView * Mathf.Deg2Rad * .5f));
            float fx = fy * frame.Width / (frame.Height * camera.aspect);
            float cx = (frame.Width - 1) * .5f, cy = (frame.Height - 1) * .5f;
            int columns = (frame.Width-pixelOffset+PixelStride-1)/PixelStride;
            int rows = (frame.Height-pixelOffset+PixelStride-1)/PixelStride;
            if (columns <= 0 || rows <= 0) return;
            // Mesh winding must not make opaque surfaces transparent to the
            // sensor. Per-query backface hits leave global flight physics intact.
            var query = new QueryParameters(Physics.DefaultRaycastLayers, false,
                QueryTriggerInteraction.Ignore, true);
            commands = new NativeArray<RaycastCommand>(rows*columns, Allocator.TempJob);
            hits = new NativeArray<RaycastHit>(commands.Length, Allocator.TempJob);
            int index = 0;
            for (int row = pixelOffset; row < frame.Height; row += PixelStride)
            for (int column = pixelOffset; column < frame.Width; column += PixelStride)
            {
                var optical = new Vector3((column-cx)/fx, -(row-cy)/fy, 1f);
                float scale = optical.magnitude;
                commands[index++] = new RaycastCommand(frame.CameraPosition,
                    frame.CameraRotation*(optical/scale), query, ForwardObstacleCamera.MaximumDepth*scale);
            }
            RaycastCommand.ScheduleBatch(commands, hits, 64, 1).Complete();
            index = 0;
            for (int row = pixelOffset; row < frame.Height; row += PixelStride)
            for (int column = pixelOffset; column < frame.Width; column += PixelStride)
            {
                var hit = hits[index];
                float scale = commands[index++].distance/ForwardObstacleCamera.MaximumDepth;
                float depth = float.PositiveInfinity;
                if (hit.colliderEntityId != EntityId.None)
                {
                    depth = hit.distance / scale;
                    if (depth < ForwardObstacleCamera.MinimumDepth) depth = float.NaN;
                }
                frame.DepthMetres[row * frame.Width + column] = depth;
            }
        }
        finally
        {
            if (hits.IsCreated) hits.Dispose();
            if (commands.IsCreated) commands.Dispose();
            for (int i = 0; i < ownColliders.Length; i++)
                if (ownColliders[i] != null) ownColliders[i].enabled = enabled[i];
            Physics.SyncTransforms();
        }
    }
}
