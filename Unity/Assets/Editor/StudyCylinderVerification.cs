using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Security.Cryptography;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Batch-only, unsaved course survey. Never supplies navigation data.</summary>
public static class StudyCylinderVerification
{
    [Serializable] sealed class Measurement
    {
        public string name;
        public Vector3 corner, minimum, maximum;
    }

    [Serializable] sealed class Report
    {
        public string configuration_sha256;
        public Measurement[] aircraft;
        public Measurement gripper;
        public float radius;
        public string[] conflicts;
    }

    public static void Run()
    {
        if (!Application.isBatchMode || Application.isPlaying)
            throw new InvalidOperationException("Run only in a fresh batch Editor.");
        EditorSceneManager.OpenScene(TwoWarehouseCourseBuilder.ScenePath);
        var course = UnityEngine.Object.FindAnyObjectByType<WarehouseCourse>();
        var root = course.drone.transform;
        var settings = Resources.Load<FlightSettings>("ReferenceFlight");
        settings.Validate();
        FlightGeometry.AddRotorRegions(root, settings);
        var gripper = FlightGeometry.AddFittingRegions(root, course.drone);
        const string path = "../ROS1/package/config/sensor_study/warehouse-corners-v10.json";
        var config = JsonUtility.FromJson<StudySensorRig.Configuration>(File.ReadAllText(path));
        config.Validate();
        foreach (var head in config.sources)
            StudySensorRig.ConfigureHousing(new GameObject(head.id).transform, root, head);

        var parts = StudyGeometryAudit.Capture(course.drone).components;
        Measurement Measure(StudyGeometryAudit.Component part) => new Measurement {
            name = part.name == "StudyHousing" ? part.source.transform.parent.name : part.name,
            corner = part.outermostHorizontalCorner,
            minimum = part.minimum_unity_body, maximum = part.maximum_unity_body
        };
        var report = new Report {
            aircraft = parts.Where(p => p.source != gripper).Select(Measure).ToArray(),
            gripper = Measure(parts.Single(p => p.source == gripper))
        };
        using (var sha = SHA256.Create())
            report.configuration_sha256 = BitConverter.ToString(sha.ComputeHash(File.ReadAllBytes(path)))
                .Replace("-", "").ToLowerInvariant();
        report.radius = report.aircraft.Max(p => new Vector2(p.corner.x, p.corner.z).magnitude);
        float radius = Mathf.Ceil(report.radius * 1000) / 1000;
        float bottom = Mathf.Floor(report.aircraft.Min(p => p.minimum.y) * 1000) / 1000;
        float top = Mathf.Ceil(report.aircraft.Max(p => p.maximum.y) * 1000) / 1000;
        var conflicts = new HashSet<string>();
        // The enclosing square is conservative. A hit needs finer investigation.
        void Survey(string label, Vector3 start, Vector3 end, float margin)
        {
            void Check(Collider other)
            {
                if (!other.transform.IsChildOf(root)) conflicts.Add(label + ":" + other.name);
            }
            void Sweep(Vector3 offset, Vector3 half)
            {
                Vector3 delta = end - start;
                half += Vector3.one * margin;
                foreach (var other in Physics.OverlapBox(start + offset, half, Quaternion.identity,
                    Physics.AllLayers, QueryTriggerInteraction.Ignore)) Check(other);
                if (delta == Vector3.zero) return;
                foreach (var hit in Physics.BoxCastAll(start + offset, half, delta.normalized,
                    Quaternion.identity, delta.magnitude, Physics.AllLayers, QueryTriggerInteraction.Ignore))
                    Check(hit.collider);
            }
            Sweep(Vector3.up * ((bottom + top) / 2),
                new Vector3(radius, (top - bottom) / 2, radius));
            Sweep((report.gripper.minimum + report.gripper.maximum) / 2,
                (report.gripper.maximum - report.gripper.minimum) / 2);
        }
        if (Quaternion.Angle(root.rotation, Quaternion.identity) > .001f)
            throw new InvalidOperationException("Expected level, identity saved start.");
        Survey("initial", root.position, root.position, 0);
        var route = TwoWarehouseCourseBuilder.DiagnosticRoute();
        for (int i = 0; i < route.Length; i++)
            Survey("segment " + i, i == 0 ? root.position : route[i - 1], route[i], .25f);
        Survey("destination", route.Last(), route.Last(), .25f);

        var probe = new GameObject("Cylinder tangent").AddComponent<BoxCollider>();
        probe.size = Vector3.one * .02f;
        probe.transform.position = root.position + Vector3.right * (radius + .01f);
        Physics.SyncTransforms();
        Survey("probe", root.position, root.position, 0);
        if (!conflicts.Remove("probe:" + probe.name))
            throw new InvalidOperationException("Missed tangent contact.");
        report.conflicts = conflicts.ToArray();
        File.WriteAllText("Library/study-cylinder.json", JsonUtility.ToJson(report, true));
        Debug.Log($"CYLINDER_SURVEY radius={report.radius} conflicts={string.Join(",", conflicts)}");
    }
}
