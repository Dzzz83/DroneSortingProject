using System;
using System.IO;
using UnityEngine;

/// <summary>Independent mass/parallel-axis/tensor vectors for the reference study.</summary>
public static class StudyModelVerification
{
    static int checks;
    static void Require(bool condition, string message)
    {
        checks++;
        if (!condition) throw new InvalidOperationException(message);
    }

    public static void Run(string output)
    {
        if (Application.isPlaying) throw new InvalidOperationException("Stop Play first.");
        checks = 0;
        var reference = ScriptableObject.CreateInstance<FlightSettings>();
        FlightSettings composed = null;
        try
        {
            var head = new StudySensorRig.Head {
                id = "test", kind = "tof", required = true, mass_kg = .1f,
                mount_position = new Vector3(0, 0, 1.04f), mount_rotation = Quaternion.identity,
                width = 1, height = 1, horizontal_fov_degrees = 45, vertical_fov_degrees = 45,
                minimum_range = .1f, maximum_range = 4, interval_seconds = .1f
            };
            var configuration = new StudySensorRig.Configuration { schema_version = 1, id = "test", sources = new[] { head } };
            composed = StudyMassProperties.Compose(reference, configuration);
            Require(Mathf.Abs(composed.mass - 4.1f) < 1e-6, "Sensor mass added once");
            Require(Mathf.Abs(composed.packageMass - 1) < 1e-6, "Jointed payload stays separate");
            Require(Vector3.Distance(composed.centerOfMass, new Vector3(0, 0, 1f / 41)) < 1e-6, "Weighted COM reference");
            Require(reference.mass == 4 && reference.centerOfMass == Vector3.zero, "Reference asset remains unchanged");
            double[,] actual = StudyMassProperties.Tensor(composed.inertia, composed.inertiaRotation);
            var expected = new double[,] { { 1.697587642, 0, 0 }, { 0, 2.497694309, 0 }, { 0, 0, 1.600133333 } };
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                Require(Math.Abs(actual[row, column] - expected[row, column]) < 1e-6, "Independent uniform-box/parallel-axis value");

            // Analytic 45-degree Z rotation of diag(1,2,3): xy product is -0.5.
            var tensor = new double[,] { { 1.5, -.5, 0 }, { -.5, 1.5, 0 }, { 0, 0, 3 } };
            StudyMassProperties.PrincipalAxes(tensor, out Vector3 moments, out Quaternion orientation);
            double[,] reconstructed = StudyMassProperties.Tensor(moments, orientation);
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                Require(Math.Abs(reconstructed[row, column] - tensor[row, column]) < 1e-6, "Products of inertia retained");
            reference.inertia = new Vector3(1, 2, 3);
            reference.inertiaRotation = Quaternion.Euler(0, 0, 45);
            Require(Vector3.Distance(reference.InertiaTimes(Vector3.up), new Vector3(-.5f, 1.5f, 0)) < 1e-6,
                "Body-space tensor multiplication");
            Require(Mathf.Abs(reference.YawInertia - 1.5f) < 1e-6, "Yaw uses body axis rather than principal moment index");
            var rate = new Vector3(1, 2, 3);
            Require(Vector3.Distance(FlightMath.RateTorque(rate, rate, reference), new Vector3(10.5f, -7.5f, 1.5f)) < 1e-5,
                "Independent rotated gyroscopic vector");
            var coupled = new double[,] { { 4, 1, 1 }, { 1, 4, 1 }, { 1, 1, 4 } };
            StudyMassProperties.PrincipalAxes(coupled, out moments, out orientation);
            var sorted = new[] { moments.x, moments.y, moments.z };
            Array.Sort(sorted);
            Require(Mathf.Abs(sorted[0] - 3) < 1e-5 && Mathf.Abs(sorted[1] - 3) < 1e-5 && Mathf.Abs(sorted[2] - 6) < 1e-5,
                "Repeated eigenvalues and three products of inertia");
            foreach (var invalidTensor in new[] {
                new double[,] { { double.NaN, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } },
                new double[,] { { 1, 1, 0 }, { 0, 1, 0 }, { 0, 0, 1 } },
                new double[,] { { -1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } } })
            {
                bool refused = false;
                try { StudyMassProperties.PrincipalAxes(invalidTensor, out _, out _); }
                catch (ArgumentException) { refused = true; }
                Require(refused, "Invalid tensor blocks model composition");
            }
            // Independent below-aperture vectors: the 0.1 kg casing centre is
            // one metre above the 4 kg aircraft. Rotation is checked separately.
            reference.inertia = new Vector3(1.6f, 2.4f, 1.6f);
            reference.inertiaRotation = Quaternion.identity;
            head.kind = "lidar";
            head.housing_model = "below_aperture_box_v1";
            head.mount_position = new Vector3(0, 1.04f, 0);
            UnityEngine.Object.DestroyImmediate(composed);
            composed = StudyMassProperties.Compose(reference, configuration);
            Require(Vector3.Distance(composed.centerOfMass, new Vector3(0, 1f / 41, 0)) < 1e-6,
                "Below-aperture casing weighted COM");
            actual = StudyMassProperties.Tensor(composed.inertia, composed.inertiaRotation);
            expected = new double[,] { { 1.697587642, 0, 0 }, { 0, 2.400133333, 0 }, { 0, 0, 1.697694309 } };
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                Require(Math.Abs(actual[row, column] - expected[row, column]) < 1e-6, "Below-aperture independent tensor");
            head.mount_position = new Vector3(-1.04f, 0, 0);
            head.mount_rotation = Quaternion.Euler(0, 0, 90);
            UnityEngine.Object.DestroyImmediate(composed);
            composed = StudyMassProperties.Compose(reference, configuration);
            Require(Vector3.Distance(composed.centerOfMass, new Vector3(-1f / 41, 0, 0)) < 1e-6,
                "Rotated below-aperture casing weighted COM");
            actual = StudyMassProperties.Tensor(composed.inertia, composed.inertiaRotation);
            expected = new double[,] { { 1.600133333, 0, 0 }, { 0, 2.497587642, 0 }, { 0, 0, 1.697694309 } };
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++)
                Require(Math.Abs(actual[row, column] - expected[row, column]) < 1e-6, "Rotated below-aperture independent tensor");
            foreach (string model in new[] { "unknown", "below_aperture_box_v1" })
            {
                head.housing_model = model;
                head.kind = "tof";
                bool refused = false;
                try { configuration.Validate(); }
                catch (ArgumentException) { refused = true; }
                Require(refused, "Unsupported housing model/kind is rejected");
            }
            head.housing_model = null;
            head.mass_kg = 0;
            bool rejected = false;
            try { var invalid = StudyMassProperties.Compose(reference, configuration); UnityEngine.Object.DestroyImmediate(invalid); }
            catch (ArgumentException) { rejected = true; }
            Require(rejected, "Unspecified sensor mass blocks model audit");
            Directory.CreateDirectory(output);
            File.WriteAllText(Path.Combine(output, "model-checks.txt"), "PASS " + checks + " assertions");
            Debug.Log("STUDY_MODEL_CHECKS_PASS " + checks);
        }
        finally
        {
            if (composed != null) UnityEngine.Object.DestroyImmediate(composed);
            UnityEngine.Object.DestroyImmediate(reference);
        }
    }
}
