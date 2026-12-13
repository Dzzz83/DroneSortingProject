using System;
using System.IO;
using System.Threading.Tasks;
using UnityEngine;
using UnityEngine.SceneManagement;

/// <summary>Independent casing/ray intersections in a disposable local physics scene.</summary>
public static class StudyHousingVerification
{
    // Run in Play Mode; the caller owns the outer warehouse/bench session.
    public static async Task<int> Run(string output)
    {
        if (!Application.isPlaying) throw new InvalidOperationException("Housing ray checks require Play Mode.");
        Directory.CreateDirectory(output);
        File.WriteAllText(Path.Combine(output, "housing-checks.txt"), "");
        var scene = SceneManager.CreateScene("Housing isolated audit", new CreateSceneParameters(LocalPhysicsMode.Physics3D));
        int checks = 0;
        try
        {
            var physics = scene.GetPhysicsScene();
            var casing = new GameObject("Audit casing");
            SceneManager.MoveGameObjectToScene(casing, scene);
            var box = casing.AddComponent<BoxCollider>();
            box.size = StudyMassProperties.HousingSize;
            var head = new StudySensorRig.Head { kind = "lidar", width = 128, height = 16,
                horizontal_fov_degrees = 360, vertical_fov_degrees = 90 };
            foreach (string model in new[] { "rear_box_v1", "below_aperture_box_v1" })
            {
                head.housing_model = model;
                box.center = StudyMassProperties.HousingCenterFor(head);
                Physics.SyncTransforms();
                int horizontalHits = 0, beamHits = 0;
                for (int azimuth = 0; azimuth < 3600; azimuth++)
                {
                    float angle = azimuth * Mathf.PI / 1800;
                    var direction = new Vector3(Mathf.Sin(angle), 0, Mathf.Cos(angle));
                    bool hit = physics.Raycast(Vector3.zero, direction, out RaycastHit result, 15);
                    bool expected = Intersects(direction, model, out float expectedDistance);
                    if (hit != expected || hit && Mathf.Abs(result.distance - expectedDistance) > .00001f)
                        throw new Exception("Horizontal intersection mismatch " + model + " " + azimuth);
                    if (hit) horizontalHits++;
                    checks++;
                }
                for (int row = 0; row < head.height; row++)
                for (int col = 0; col < head.width; col++)
                {
                    var optical = StudySensorRig.Beam(head, row, col);
                    var direction = new Vector3(optical.x, -optical.y, optical.z);
                    bool hit = physics.Raycast(Vector3.zero, direction, out RaycastHit result, 15);
                    bool expected = Intersects(direction, model, out float expectedDistance);
                    if (hit != expected || hit && Mathf.Abs(result.distance - expectedDistance) > .00001f)
                        throw new Exception("Beam intersection mismatch " + model + " " + row + "/" + col);
                    if (hit) beamHits++;
                    checks++;
                }
                if (model == "below_aperture_box_v1" && horizontalHits != 0)
                    throw new Exception("Own casing blocks horizontal rays");
                File.AppendAllText(output + "/housing-checks.txt", model + " horizontal_hits=" + horizontalHits + "/3600 beam_hits=" + beamHits + "/2048\n");
            }
            // With the casing below the aperture, targets remain visible in
            // every cardinal direction. A nearer opaque body must still stop rays.
            var target = new GameObject("Audit external target");
            SceneManager.MoveGameObjectToScene(target, scene);
            var surface = target.AddComponent<BoxCollider>();
            surface.size = Vector3.one * .1f;
            foreach (var direction in new[] { Vector3.forward, Vector3.back, Vector3.left, Vector3.right })
            {
                target.transform.position = direction * 2;
                Physics.SyncTransforms();
                if (!physics.Raycast(Vector3.zero, direction, out RaycastHit hit, 15) ||
                    hit.collider != surface || Mathf.Abs(hit.distance - 1.95f) > .00001f)
                    throw new Exception("External target is not measured at its first surface");
                checks++;
            }
            target.transform.position = Vector3.forward * .1f;
            Physics.SyncTransforms();
            if (!physics.Raycast(Vector3.zero, Vector3.forward, out RaycastHit near, 15) ||
                near.collider != surface || near.distance >= .3f)
                throw new Exception("Too-near opaque target must block the background");
            checks++;
            File.AppendAllText(output + "/housing-checks.txt", "PASS " + checks + " ray checks; distance tolerance 0.00001 m\n");
        }
        finally
        {
            var unloading = SceneManager.UnloadSceneAsync(scene);
            while (!unloading.isDone) await Task.Yield();
        }
        return checks;
    }

    static bool Intersects(Vector3 direction, string model, out float distance)
    {
        // Independent literal bounds, not the production resolver/Bounds.IntersectRay.
        Vector3 low = model == "rear_box_v1" ? new Vector3(-.06f, -.02f, -.06f) : new Vector3(-.06f, -.06f, -.02f);
        Vector3 high = model == "rear_box_v1" ? new Vector3(.06f, .02f, -.02f) : new Vector3(.06f, -.02f, .02f);
        float entry = 0, exit = 15;
        for (int axis = 0; axis < 3; axis++)
        {
            if (Mathf.Abs(direction[axis]) < 1e-8f)
            {
                if (low[axis] > 0 || high[axis] < 0) { distance = 0; return false; }
                continue;
            }
            float a = low[axis] / direction[axis], b = high[axis] / direction[axis];
            entry = Mathf.Max(entry, Mathf.Min(a, b));
            exit = Mathf.Min(exit, Mathf.Max(a, b));
        }
        distance = entry;
        return entry <= exit;
    }
}
