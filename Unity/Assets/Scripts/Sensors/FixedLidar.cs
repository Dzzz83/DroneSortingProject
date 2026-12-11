using System;
using RosMessageTypes.Sensor;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;

/// <summary>One rigid LiDAR mount. Each sector is an instantaneous geometric acquisition.</summary>
[DisallowMultipleComponent]
public sealed class FixedLidar : MonoBehaviour
{
    public const string Frame = "lidar_link";
    public const int Channels = 32, Columns = 512, SectorColumns = 128;
    public const float MinimumRange = .3f, MaximumRange = 15f;
    public static readonly Vector3 MountPosition = new Vector3(0, .85f, 0);
    public Transform Mount { get; private set; }
    static readonly Vector3[] BeamDirections = CreateBeamDirections();

    static Vector3[] CreateBeamDirections()
    {
        var directions = new Vector3[Channels * Columns];
        for (int row = 0; row < Channels; row++)
        for (int column = 0; column < Columns; column++)
        {
            float elevation = (-45f + 90f * row / (Channels - 1)) * Mathf.Deg2Rad;
            float azimuth = column * 2 * Mathf.PI / Columns;
            directions[row * Columns + column] = new Vector3(Mathf.Cos(elevation) * Mathf.Cos(azimuth),
                Mathf.Cos(elevation) * Mathf.Sin(azimuth), Mathf.Sin(elevation));
        }
        return directions;
    }
    ROSConnection ros;
    WarehouseCourse course;
    bool requested;
    int sector;
    uint sequence;
    double nextCapture;

    [Serializable]
    public sealed class CaptureMetadata
    {
        public string session, source = "fixed_lidar";
        public int reset_sequence, sector, channels = Channels, columns = Columns;
        public uint capture_sequence, seconds, nanoseconds;
        public float minimum_range = MinimumRange, maximum_range = MaximumRange;
        public Vector3 position, root;
        public Quaternion rotation, body_rotation;
    }

    public sealed class Observation
    {
        public PointCloud2Msg Cloud;
        public CaptureMetadata Metadata;
    }

    public void EnsureMount()
    {
        if (Mount != null) return;
        Mount = new GameObject("FixedLidarMount").transform;
        Mount.SetParent(transform, false);
        Mount.localPosition = MountPosition;
        Mount.localRotation = Quaternion.identity;
        // Housing below the optical window; the scan origin is outside its solid.
        AddSolid("LidarHousing", new Vector3(0, -.10f, 0), new Vector3(.05f, .08f, .05f));
        AddSolid("LidarBracket", new Vector3(0, -.21f, 0), new Vector3(.025f, .32f, .025f));
        GetComponent<WarehouseCourse>()?.RefreshFlightColliders();
    }

    void AddSolid(string name, Vector3 position, Vector3 size)
    {
        var solid = GameObject.CreatePrimitive(PrimitiveType.Cube);
        solid.name = name;
        solid.transform.SetParent(Mount, false);
        solid.transform.localPosition = position;
        solid.transform.localScale = size;
    }

    void Start()
    {
        course = GetComponent<WarehouseCourse>();
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PointCloud2Msg>(DroneRosTopics.LidarPoints, queue_size: 1);
        ros.RegisterPublisher<StringMsg>(DroneRosTopics.LidarCapture, queue_size: 1);
        ros.Subscribe<BoolMsg>(DroneRosTopics.LidarEnabled, message => {
            requested = message.data;
            if (requested)
            {
                EnsureMount();
                GetComponent<ForwardObstacleCamera>().enabled = false;
            }
        });
    }

    void LateUpdate()
    {
        if (!requested || !ros.HasConnectionThread || ros.HasConnectionError ||
            Time.unscaledTimeAsDouble < nextCapture) return;
        // Never backdate scans or fabricate sectors missed during slow frames.
        // Ten sectors/s (2.5 complete revolutions/s) bounds mapping work while
        // retaining every beam direction. This is a geometric simulation rate,
        // not a claim about a hardware scanner's rotation frequency.
        nextCapture = Time.unscaledTimeAsDouble + .1;
        var observation = CaptureSector(sector);
        sector = (sector+1)%4;
        ros.Publish(DroneRosTopics.LidarCapture, new StringMsg(JsonUtility.ToJson(observation.Metadata)));
        ros.Publish(DroneRosTopics.LidarPoints, observation.Cloud);
    }

    public Observation CaptureSector(int sectorIndex)
    {
        if (sectorIndex < 0 || sectorIndex >= 4) throw new ArgumentOutOfRangeException(nameof(sectorIndex));
        EnsureMount();
        Physics.SyncTransforms();
        var stamp = DroneCameraMessages.UtcStamp();
        var rotation = DroneRosFrames.ToRosBodyRotation(transform.rotation);
        int count = Channels*SectorColumns;
        var data = new byte[count*16];
        var handling = GetComponent<DroneDelivery.PackageHandling>();
        Transform heldPackage = handling != null && handling.HasPackage ? handling.HeldPackage.transform : null;
        bool insideSolid = Physics.OverlapSphere(Mount.position, .001f,
            Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore).Length != 0;
        for (int row = 0; row < Channels; row++)
        for (int column = 0; column < SectorColumns; column++)
        {
            // Immutable uniform beam calibration; this is not OS0 factory calibration.
            Vector3 local = BeamDirections[row * Columns + sectorIndex * SectorColumns + column];
            Vector3 direction = transform.TransformDirection(new Vector3(local.y, local.z, -local.x));
            float range = MaximumRange;
            byte state = insideSolid ? (byte)0 : (byte)2;
            if (!insideSolid && Physics.Raycast(Mount.position, direction, out RaycastHit hit,
                    MaximumRange, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore))
            {
                range = hit.distance;
                bool self = hit.collider.transform.IsChildOf(transform) ||
                    (heldPackage != null && hit.collider.transform.IsChildOf(heldPackage));
                state = range < MinimumRange ? (byte)0 :
                    self ? (byte)3 : (byte)1;
            }
            Vector3 point = state == 0 ? Vector3.one*float.NaN : local*range;
            int offset = (row*SectorColumns+column)*16;
            Buffer.BlockCopy(BitConverter.GetBytes(point.x), 0, data, offset, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(point.y), 0, data, offset+4, 4);
            Buffer.BlockCopy(BitConverter.GetBytes(point.z), 0, data, offset+8, 4);
            data[offset+12] = state; // 0 invalid, 1 surface, 2 measured clear, 3 self return.
        }
        course = GetComponent<WarehouseCourse>();
        return new Observation {
            Cloud = new PointCloud2Msg {
                header = new HeaderMsg(sequence, stamp, Frame), height = Channels, width = SectorColumns,
                fields = new[] {
                    new PointFieldMsg("x",0,7,1), new PointFieldMsg("y",4,7,1),
                    new PointFieldMsg("z",8,7,1), new PointFieldMsg("return_state",12,2,1) },
                is_bigendian = !BitConverter.IsLittleEndian, point_step = 16,
                row_step = SectorColumns*16, data = data, is_dense = false },
            Metadata = new CaptureMetadata {
                session = course.UnitySessionId, reset_sequence = course.ResetSequence,
                capture_sequence = sequence++, seconds = stamp.sec, nanoseconds = stamp.nanosec,
                sector = sectorIndex, position = DroneRosFrames.ToRosWorld(Mount.position),
                root = DroneRosFrames.ToRosWorld(transform.position), rotation = rotation,
                body_rotation = rotation }
        };
    }
}
