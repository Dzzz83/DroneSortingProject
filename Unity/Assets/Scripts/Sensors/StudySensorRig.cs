using System;
using System.Collections.Generic;
using System.IO;
using DroneDelivery;
using UnityEngine;
using UnityEngine.Rendering.HighDefinition;

/// <summary>Opt-in study acquisition. No ROS subscriptions or flight authority.</summary>
public sealed class StudySensorRig : IDisposable
{
    [Serializable] public sealed class Configuration
    {
        public int schema_version;
        public string id;
        public Head[] sources;

        public void Validate()
        {
            if (schema_version != 1 || !SafeId(id) || sources == null || sources.Length < 1 || sources.Length > 16)
                throw new ArgumentException("Invalid study configuration.");
            var ids = new HashSet<string>();
            bool required = false;
            foreach (var head in sources)
            {
                if (head == null) throw new ArgumentException("Missing study head.");
                head.Validate();
                if (!ids.Add(head.id)) throw new ArgumentException("Duplicate source ID.");
                required |= head.required;
            }
            if (!required) throw new ArgumentException("Declare at least one required source.");
        }
    }

    [Serializable] public sealed class Head
    {
        public string id, kind;
        public string housing_model;
        public bool required;
        public Vector3 mount_position;
        public Quaternion mount_rotation;
        public int width, height;
        public int depth_stride; // Omitted in older camera configs, defaulting to four on the wire.
        public float horizontal_fov_degrees, vertical_fov_degrees;
        public float minimum_range, maximum_range, interval_seconds;
        // Assumed complete sensor+housing mass, represented by the uniform housing box.
        // Zero is retained for historical geometry-only recordings, never model audit.
        public float mass_kg;

        public void Validate()
        {
            float norm = mount_rotation.x * mount_rotation.x + mount_rotation.y * mount_rotation.y +
                mount_rotation.z * mount_rotation.z + mount_rotation.w * mount_rotation.w;
            if (depth_stride != 0 && (kind != "camera" || (depth_stride != 2 && depth_stride != 4)))
                throw new ArgumentException("Invalid camera depth stride for " + id);
            if (!SafeId(id) || (kind != "camera" && kind != "lidar" && kind != "tof") ||
                !FlightMath.Finite(mount_position) || !float.IsFinite(norm) || Mathf.Abs(norm - 1) > .001f ||
                width < 1 || height < 1 || (long)width * height > 1000000 ||
                !float.IsFinite(minimum_range) || !float.IsFinite(maximum_range) ||
                minimum_range <= 0 || maximum_range <= minimum_range ||
                !float.IsFinite(mass_kg) || mass_kg < 0 ||
                !float.IsFinite(interval_seconds) || interval_seconds < .02f ||
                !float.IsFinite(horizontal_fov_degrees) || !float.IsFinite(vertical_fov_degrees) ||
                horizontal_fov_degrees <= 0 || horizontal_fov_degrees > (kind == "lidar" ? 360 : 170) ||
                vertical_fov_degrees <= 0 || vertical_fov_degrees >= 170)
                throw new ArgumentException("Invalid study head " + id);
            StudyMassProperties.HousingCenterFor(this); // Validate the selected physical model too.
            if (kind == "camera")
            {
                float expected = 2 * Mathf.Atan(Mathf.Tan(horizontal_fov_degrees * Mathf.Deg2Rad / 2) * height / width) * Mathf.Rad2Deg;
                if (Mathf.Abs(expected - vertical_fov_degrees) > .001f)
                    throw new ArgumentException("Camera horizontal/vertical calibration disagrees.");
            }
        }
    }

    [Serializable] public sealed class Record
    {
        public int schema_version = 1, reset_sequence, sequence, width, height;
        public string configuration, source, kind, frame, session, health = "ok";
        public string phase;
        public string configuration_sha256;
        public string rgb_encoding;
        public uint seconds, nanoseconds;
        public int sample_stride;
        public double acquired_utc_s, simulation_time_s, capture_ms;
        public Vector3 position, root;
        public Quaternion rotation, body_rotation;
        public bool loaded;
        public double[] intrinsics;
        public DroneCameraPublisher.SelfGeometry self_geometry;
    }

    public sealed class Acquisition
    {
        public int cameraStride = 4;
        public Record record;
        public float[] samples;
        public byte[] states;
        public byte[] rgb;
    }

    sealed class Sensor : IDisposable
    {
        public Head head;
        public GameObject mount;
        public DroneRgbCamera camera;
        public RgbDepthCapture capture;
        public int sequence;
        public void Dispose()
        {
            capture?.Dispose();
            if (mount != null) UnityEngine.Object.Destroy(mount);
        }
    }

    readonly Configuration configuration;
    readonly PackageHandling handling;
    readonly WarehouseCourse course;
    readonly List<Sensor> sensors = new List<Sensor>();
    bool disposed;

    public StudySensorRig(Configuration configuration, PackageHandling handling)
    {
        configuration.Validate();
        this.configuration = configuration;
        this.handling = handling;
        course = handling.GetComponent<WarehouseCourse>();
        if (course == null) throw new ArgumentException("Study capture needs course identities.");
        try
        {
            foreach (var head in configuration.sources)
            {
                var sensor = new Sensor { head = head, mount = new GameObject("Study_" + head.id) };
                sensors.Add(sensor);
                ConfigureHousing(sensor.mount.transform, handling.transform, head);
                if (head.kind == "camera")
                {
                    sensor.camera = sensor.mount.AddComponent<DroneRgbCamera>();
                    sensor.camera.ConfigureLens(head.width, head.height, head.vertical_fov_degrees);
                    sensor.camera.SensorCamera.nearClipPlane = .001f;
                    sensor.camera.SensorCamera.farClipPlane = Mathf.Max(30, head.maximum_range + 1);
                    sensor.capture = new RgbDepthCapture(sensor.camera, head.minimum_range, head.maximum_range);
                }
            }
            course.RefreshFlightColliders();
        }
        catch { Dispose(); throw; }
    }

    public void ConfigureDepthOnlyViews(string rgbSource)
    {
        // The metric pass reads opaque depth before transparents. Keep the RGB
        // view's lighting and every camera's lens, clipping and depth pass intact.
        var effects = new[] { FrameSettingsField.ShadowMaps, FrameSettingsField.SSAO,
            FrameSettingsField.SSGI, FrameSettingsField.Volumetrics, FrameSettingsField.Postprocess };
        foreach (var sensor in sensors)
        {
            if (sensor.camera == null || sensor.head.id == rgbSource) continue;
            var data = sensor.camera.GetComponent<HDAdditionalCameraData>();
            data.customRenderingSettings = true;
            foreach (var effect in effects)
            {
                data.renderingPathCustomFrameSettings.SetEnabled(effect, false);
                data.renderingPathCustomFrameSettingsOverrideMask.mask[(uint)effect] = true;
            }
        }
    }

    // The offline course evaluator needs identical mounts without rendering cameras.
    public static void ConfigureHousing(Transform mount, Transform root, Head head)
    {
        mount.SetParent(root, false);
        mount.SetLocalPositionAndRotation(head.mount_position, head.mount_rotation);
        // Physical casing participates in sensing, collision and clearance.
        var housing = GameObject.CreatePrimitive(PrimitiveType.Cube);
        housing.name = "StudyHousing";
        housing.transform.SetParent(mount, false);
        housing.transform.localPosition = StudyMassProperties.HousingCenterFor(head);
        housing.transform.localScale = StudyMassProperties.HousingSize;
    }

    public static bool SafeId(string value)
    {
        if (string.IsNullOrEmpty(value) || value.Length > 64) return false;
        foreach (char character in value)
            if (!(character >= 'a' && character <= 'z') && !(character >= '0' && character <= '9') && character != '_' && character != '-') return false;
        return true;
    }

    public static Vector3 Beam(Head head, int row, int column)
    {
        float x = (column + .5f) / head.width * 2 - 1;
        float y = (row + .5f) / head.height * 2 - 1;
        if (head.kind == "lidar")
        {
            float azimuth = x * head.horizontal_fov_degrees * Mathf.Deg2Rad / 2;
            float elevation = -y * head.vertical_fov_degrees * Mathf.Deg2Rad / 2;
            return new Vector3(Mathf.Sin(azimuth) * Mathf.Cos(elevation), -Mathf.Sin(elevation), Mathf.Cos(azimuth) * Mathf.Cos(elevation));
        }
        return new Vector3(x * Mathf.Tan(head.horizontal_fov_degrees * Mathf.Deg2Rad / 2),
            y * Mathf.Tan(head.vertical_fov_degrees * Mathf.Deg2Rad / 2), 1).normalized;
    }

    public Record Capture(int index, string folder, string phase = "stationary")
    {
        var acquisition = Acquire(index, phase);
        Save(acquisition, folder);
        return acquisition.record;
    }

    public Acquisition Acquire(int index, string phase = "stationary", bool includeRgb = false)
    {
        if (disposed) throw new ObjectDisposedException(nameof(StudySensorRig));
        Sensor sensor = sensors[index];
        Head head = sensor.head;
        if (includeRgb && head.kind != "camera") throw new ArgumentException("RGB requires a camera source.");
        Physics.SyncTransforms();
        var stamp = DroneCameraMessages.UtcStamp();
        double started = DroneTelemetryPublisher.UtcSeconds();
        Transform mount = sensor.mount.transform;
        // Cameras describe the rendered visual pose. Range queries must instead
        // share one current physics snapshot with their metadata and self bounds.
        var physics = head.kind == "camera" ? null : new StudyPhysicsSnapshot(handling);
        Vector3 rootPosition = physics == null ? handling.transform.position : physics.Position;
        Quaternion bodyRotation = physics == null ? handling.transform.rotation : physics.Rotation;
        Vector3 sourcePosition = physics == null ? mount.position : rootPosition + bodyRotation * head.mount_position;
        Quaternion sourceRotation = physics == null ? mount.rotation : bodyRotation * head.mount_rotation;
        var record = new Record {
            configuration = configuration.id, source = head.id, kind = head.kind,
            rgb_encoding = includeRgb ? "rgb8" : "",
            phase = phase,
            frame = "study_" + head.id + "_optical", session = course.UnitySessionId,
            reset_sequence = course.ResetSequence, sequence = sensor.sequence++,
            seconds = stamp.sec, nanoseconds = stamp.nanosec,
            acquired_utc_s = stamp.sec + stamp.nanosec / 1e9, simulation_time_s = Time.timeAsDouble,
            width = head.width, height = head.height,
            root = DroneRosFrames.ToRosWorld(rootPosition),
            body_rotation = DroneRosFrames.ToRosBodyRotation(bodyRotation),
            loaded = handling.HasPackage,
            self_geometry = physics == null
                ? handling.GetComponent<DroneCameraPublisher>().CaptureSelfGeometry(stamp)
                : physics.CaptureSelfGeometry(handling, stamp)
        };
        float[] samples;
        byte[] states = null;
        byte[] rgb = null;
        if (head.kind == "camera")
        {
            RgbDepthFrame frame = sensor.capture.Capture(includeRgb);
            rgb = frame.Rgb;
            // Rendering from inside a solid can expose back faces/space beyond it.
            // Such a mounting error supplies no environmental evidence.
            if (Physics.OverlapSphere(mount.position, .001f, Physics.DefaultRaycastLayers,
                QueryTriggerInteraction.Ignore).Length != 0)
                for (int pixel = 0; pixel < frame.DepthMetres.Length; pixel++) frame.DepthMetres[pixel] = float.NaN;
            var bundle = DroneCameraMessages.BuildDepth(frame, sensor.camera.SensorCamera,
                handling.transform.position, handling.transform.rotation, (uint)record.sequence, stamp, record.frame);
            record.intrinsics = bundle.Calibration.K;
            samples = frame.DepthMetres;
        }
        else
        {
            samples = new float[head.width * head.height];
            states = new byte[samples.Length];
            bool inside = Physics.OverlapSphere(sourcePosition, .001f, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore).Length != 0;
            for (int row = 0; row < head.height; row++)
            for (int column = 0; column < head.width; column++)
            {
                int sample = row * head.width + column;
                if (inside) continue;
                Vector3 optical = Beam(head, row, column);
                Vector3 direction = sourceRotation * new Vector3(optical.x, -optical.y, optical.z);
                if (Physics.Raycast(sourcePosition, direction, out RaycastHit hit, head.maximum_range,
                    Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
                {
                    if (hit.distance < head.minimum_range) continue;
                    samples[sample] = hit.distance;
                    bool self = hit.transform.IsChildOf(handling.transform) ||
                        (handling.HasPackage && hit.transform.IsChildOf(handling.HeldPackage.transform));
                    states[sample] = self ? (byte)3 : (byte)1;
                }
                else { samples[sample] = head.maximum_range; states[sample] = 2; }
            }
        }
        record.position = DroneRosFrames.ToRosWorld(sourcePosition);
        record.rotation = Quaternion.LookRotation(DroneRosFrames.ToRosWorld(sourceRotation * Vector3.forward),
            DroneRosFrames.ToRosWorld(sourceRotation * Vector3.down));
        record.capture_ms = (DroneTelemetryPublisher.UtcSeconds() - started) * 1000;
        return new Acquisition { cameraStride = head.depth_stride == 0 ? 4 : head.depth_stride,
            record = record, samples = samples, states = states, rgb = rgb };
    }

    public static void Save(Acquisition acquisition, string folder)
    {
        var record = acquisition.record;
        Directory.CreateDirectory(folder);
        string name = Path.Combine(folder, record.source + "-" + record.sequence.ToString("D6"));
        // Preserve every IEEE bit while avoiding a managed stream write per pixel.
        // The file contract is little-endian, independently of the host byte order.
        var depthBytes = new byte[checked(acquisition.samples.Length * sizeof(float))];
        Buffer.BlockCopy(acquisition.samples, 0, depthBytes, 0, depthBytes.Length);
        if (!BitConverter.IsLittleEndian)
            for (int offset = 0; offset < depthBytes.Length; offset += sizeof(float))
                Array.Reverse(depthBytes, offset, sizeof(float));
        using (var stream = new FileStream(name + ".f32", FileMode.CreateNew))
            stream.Write(depthBytes, 0, depthBytes.Length);
        if (acquisition.states != null) File.WriteAllBytes(name + ".states", acquisition.states);
        if (acquisition.rgb != null) File.WriteAllBytes(name + ".rgb", acquisition.rgb);
        File.WriteAllText(name + ".json", JsonUtility.ToJson(record, true));
    }

    public void Dispose()
    {
        if (disposed) return;
        disposed = true;
        foreach (var sensor in sensors) sensor.Dispose();
    }
}
