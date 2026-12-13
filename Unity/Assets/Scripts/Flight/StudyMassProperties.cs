using System;
using UnityEngine;

/// <summary>Reference sensor mass composition in Unity aircraft-local metres/kg.
/// Housings are uniform boxes. The jointed package is deliberately excluded.</summary>
public static class StudyMassProperties
{
    public static readonly Vector3 HousingSize = new Vector3(.12f, .04f, .04f);
    public static readonly Vector3 HousingCenter = new Vector3(0, 0, -.04f);

    // The mount is always the optical origin. Historical configurations keep
    // their rear casing; the opt-in LiDAR casing sits below that same origin.
    public static Vector3 HousingCenterFor(StudySensorRig.Head head)
    {
        switch (head.housing_model)
        {
            case null:
            case "":
            case "rear_box_v1":
                return HousingCenter;
            case "below_aperture_box_v1" when head.kind == "lidar":
                return new Vector3(0, -.04f, 0);
            default:
                throw new ArgumentException("Unsupported study housing model: " + head.housing_model);
        }
    }

    public static FlightSettings Compose(FlightSettings reference, StudySensorRig.Configuration configuration)
    {
        reference.Validate();
        configuration.Validate();
        float mass = reference.mass;
        Vector3 weightedCenter = reference.mass * reference.centerOfMass;
        foreach (var head in configuration.sources)
        {
            if (head.mass_kg <= 0) throw new ArgumentException("Model audit requires positive sensor mass: " + head.id);
            mass += head.mass_kg;
            weightedCenter += head.mass_kg * (head.mount_position + head.mount_rotation.normalized * HousingCenterFor(head));
        }
        Vector3 center = weightedCenter / mass;
        double[,] tensor = Tensor(reference.inertia, reference.inertiaRotation);
        AddParallelAxis(tensor, reference.mass, reference.centerOfMass - center);
        foreach (var head in configuration.sources)
        {
            Vector3 size = HousingSize;
            var diagonal = head.mass_kg / 12 * new Vector3(size.y * size.y + size.z * size.z,
                size.x * size.x + size.z * size.z, size.x * size.x + size.y * size.y);
            double[,] housing = Tensor(diagonal, head.mount_rotation);
            AddParallelAxis(housing, head.mass_kg, head.mount_position + head.mount_rotation.normalized * HousingCenterFor(head) - center);
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++) tensor[row, column] += housing[row, column];
        }
        PrincipalAxes(tensor, out Vector3 moments, out Quaternion rotation);
        var result = UnityEngine.Object.Instantiate(reference);
        try
        {
            result.name = "Study reference model " + configuration.id;
            result.hideFlags = HideFlags.HideAndDontSave;
            result.mass = mass;
            result.centerOfMass = center;
            result.inertia = moments;
            result.inertiaRotation = rotation;
            result.Validate();
            return result;
        }
        catch { UnityEngine.Object.DestroyImmediate(result); throw; }
    }

    public static double[,] Tensor(Vector3 diagonal, Quaternion rotation)
    {
        rotation = rotation.normalized;
        var result = new double[3, 3];
        for (int axis = 0; axis < 3; axis++)
        {
            Vector3 direction = rotation * (axis == 0 ? Vector3.right : axis == 1 ? Vector3.up : Vector3.forward);
            for (int row = 0; row < 3; row++)
            for (int column = 0; column < 3; column++) result[row, column] += diagonal[axis] * direction[row] * direction[column];
        }
        return result;
    }

    static void AddParallelAxis(double[,] tensor, float mass, Vector3 offset)
    {
        for (int row = 0; row < 3; row++)
        for (int column = 0; column < 3; column++)
            tensor[row, column] += mass * ((row == column ? offset.sqrMagnitude : 0) - offset[row] * offset[column]);
    }

    // Jacobi rotations of a symmetric 3x3 tensor. Retain all products of inertia;
    // dropping off-diagonal terms is incorrect for offset or tilted sensors.
    public static void PrincipalAxes(double[,] tensor, out Vector3 diagonal, out Quaternion rotation)
    {
        if (tensor.GetLength(0) != 3 || tensor.GetLength(1) != 3)
            throw new ArgumentException("Inertia must be a 3x3 tensor.");
        for (int row = 0; row < 3; row++)
        for (int column = 0; column < 3; column++)
            if (!double.IsFinite(tensor[row, column]) || Math.Abs(tensor[row, column] - tensor[column, row]) > 1e-8)
                throw new ArgumentException("Inertia must be finite and symmetric.");
        var matrix = (double[,])tensor.Clone();
        var axes = new double[,] { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } };
        for (int iteration = 0; iteration < 32; iteration++)
        {
            int p = 0, q = 1;
            for (int row = 0; row < 3; row++)
            for (int column = row + 1; column < 3; column++)
                if (Math.Abs(matrix[row, column]) > Math.Abs(matrix[p, q])) { p = row; q = column; }
            if (Math.Abs(matrix[p, q]) < 1e-10) break;
            double angle = .5 * Math.Atan2(2 * matrix[p, q], matrix[q, q] - matrix[p, p]);
            double cosine = Math.Cos(angle), sine = Math.Sin(angle);
            // Similarity transform J^T I J, with columns (c,-s) and (s,c).
            for (int row = 0; row < 3; row++)
            {
                double a = matrix[row, p], b = matrix[row, q];
                matrix[row, p] = cosine * a - sine * b;
                matrix[row, q] = sine * a + cosine * b;
                a = axes[row, p]; b = axes[row, q];
                axes[row, p] = cosine * a - sine * b;
                axes[row, q] = sine * a + cosine * b;
            }
            for (int column = 0; column < 3; column++)
            {
                double a = matrix[p, column], b = matrix[q, column];
                matrix[p, column] = cosine * a - sine * b;
                matrix[q, column] = sine * a + cosine * b;
            }
        }
        if (Math.Abs(matrix[0, 1]) + Math.Abs(matrix[0, 2]) + Math.Abs(matrix[1, 2]) > 1e-6)
            throw new InvalidOperationException("Inertia diagonalization did not converge.");
        diagonal = new Vector3((float)matrix[0, 0], (float)matrix[1, 1], (float)matrix[2, 2]);
        if (!FlightMath.Finite(diagonal) || diagonal.x <= 0 || diagonal.y <= 0 || diagonal.z <= 0)
            throw new ArgumentException("Inertia must be positive definite.");
        rotation = Quaternion.LookRotation(new Vector3((float)axes[0, 2], (float)axes[1, 2], (float)axes[2, 2]),
            new Vector3((float)axes[0, 1], (float)axes[1, 1], (float)axes[2, 1]));
    }
}
