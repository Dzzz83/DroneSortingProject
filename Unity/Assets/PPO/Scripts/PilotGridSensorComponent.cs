using Unity.MLAgents.Sensors;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Uncompressed signed CHW tensors for the encoder/export pilot.
    /// The default retains the original AABB/signed fixture. PPO_SHARED_GRID opts
    /// into the shared 48/64-cell voxel capture and instantaneous collider velocities.</summary>
    public sealed class PilotGridSensorComponent : SensorComponent
    {
        public override ISensor[] CreateSensors() => new ISensor[] { new PilotGridSensor(transform) };
    }

    public sealed class PilotGridSensor : ISensor
    {
        public const int Side = 64, Channels = 5;
        private readonly Transform drone;
        private readonly LocalVoxelCapture capture = new LocalVoxelCapture();
        private readonly bool shared;
        private readonly int side;
        private readonly float[,,] values;
        public PilotGridSensor(Transform drone)
        {
            this.drone = drone;
            string configuredSide = System.Environment.GetEnvironmentVariable("PPO_SHARED_GRID");
            shared = configuredSide != null;
            side = Side;
            if (shared && (!int.TryParse(configuredSide, out side) || (side != 48 && side != 64)))
                throw new System.InvalidOperationException("PPO_SHARED_GRID must be 48 or 64.");
            values = new float[Channels, side, side];
        }
        public ObservationSpec GetObservationSpec() => ObservationSpec.Visual(Channels, side, side);
        public string GetName() => "PilotGrid";
        public CompressionSpec GetCompressionSpec() => CompressionSpec.Default();
        public byte[] GetCompressedObservation() => null;
        public void Reset() { }

        public void Update()
        {
            if (shared)
            {
                var grid = capture.Capture(drone.position, drone, side);
                float[] projected = LocalGridProjection.Project(grid, drone.position.y,
                    SafetyBox.HalfX, SafetyBox.HalfZ, SafetyBox.Below, SafetyBox.Above);
                for (int c = 0; c < Channels; c++)
                for (int y = 0; y < side; y++)
                for (int x = 0; x < side; x++) values[c, y, x] = projected[(c * side + y) * side + x];
                return;
            }
            System.Array.Clear(values, 0, values.Length);
            Vector3 origin = drone.position - new Vector3(8f, 0f, 8f);
            Vector3 centre = drone.position + Vector3.up * (SafetyBox.Above - SafetyBox.Below) / 2f;
            var colliders = Physics.OverlapBox(centre,
                new Vector3(8f, (SafetyBox.Above + SafetyBox.Below) / 2f, 8f),
                Quaternion.identity, Physics.DefaultRaycastLayers, QueryTriggerInteraction.Ignore);
            foreach (var obstacle in colliders)
            {
                Bounds bounds = obstacle.bounds;
                Fill(bounds, origin, 0, 0f);
                Fill(bounds, origin, 1, SafetyBox.HalfX);
            }
            for (int y = 0; y < side; y++)
            for (int x = 0; x < side; x++) values[4, y, x] = 1f;
            // A fixed signed fixture proves the raw transport does not PNG-clip velocity.
            // It is not a measured mover or a predictive observation.
            values[2, 0, 0] = -.5f;
            values[3, 0, 0] = .75f;
        }

        private void Fill(Bounds bounds, Vector3 origin, int channel, float margin)
        {
            int minX = Mathf.Max(0, Mathf.FloorToInt((bounds.min.x - margin - origin.x) / .25f));
            int maxX = Mathf.Min(side - 1, Mathf.FloorToInt((bounds.max.x + margin - origin.x) / .25f));
            int minY = Mathf.Max(0, Mathf.FloorToInt((bounds.min.z - margin - origin.z) / .25f));
            int maxY = Mathf.Min(side - 1, Mathf.FloorToInt((bounds.max.z + margin - origin.z) / .25f));
            for (int y = minY; y <= maxY; y++)
            for (int x = minX; x <= maxX; x++) values[channel, y, x] = 1f;
        }

        public int Write(ObservationWriter writer)
        {
            for (int c = 0; c < Channels; c++)
            for (int y = 0; y < side; y++)
            for (int x = 0; x < side; x++) writer[c, y, x] = values[c, y, x];
            return Channels * side * side;
        }
    }
}
