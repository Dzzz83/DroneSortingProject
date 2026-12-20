using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Opt-in training/inference feasibility probe; never used by the warehouse.
    /// Turn is clockwise about Unity +Y; branch 0 waits and branch 1 moves.
    /// This does not model the live STOP/restart handshake (Checkpoint 4).</summary>
    public sealed class DronePolicyPilotAgent : Agent
    {
        public const int VectorSize = 28, StackedSize = VectorSize + 3 * SafetyBox.Directions;
        public IAvoidanceCourse course;
        public bool cnn;
        private readonly TrailMemory memory = new TrailMemory();
        private readonly float[] trail = new float[TrailMemory.Size];
        private readonly float[] travel = new float[SafetyBox.Directions];
        private readonly float[] stacked = new float[3 * SafetyBox.Directions];
        private Vector3 heading, measuredVelocity, lastMeasured;
        private float speed, lastTurn, remaining;
        private int move;
        private bool hasDecided;

        public override void OnEpisodeBegin()
        {
            course.BeginEpisode(out Vector3 start, out Vector3 goal);
            transform.position = start;
            heading = (goal - start).normalized;
            heading.y = 0f;
            speed = Random.Range(.3f, 2f);
            remaining = course.RemainingDistance(start);
            lastTurn = 0f;
            move = 0;
            hasDecided = false;
            measuredVelocity = Vector3.zero;
            lastMeasured = start;
            memory.Clear();
            System.Array.Clear(stacked, 0, stacked.Length);
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            hasDecided = true;
            Vector3 goal = course.GoalPosition - transform.position;
            goal.y = 0f;
            float bearing = Vector3.SignedAngle(heading, goal, Vector3.up) * Mathf.Deg2Rad;
            sensor.AddObservation(Mathf.Sin(bearing));
            sensor.AddObservation(Mathf.Cos(bearing));
            sensor.AddObservation(Mathf.Clamp01(goal.magnitude / 20f));
            // ROS horizontal (X,Y) = Unity (X,Z). Headings and measured m/s stay signed.
            sensor.AddObservation(heading.x);
            sensor.AddObservation(heading.z);
            sensor.AddObservation((speed - .3f) / 1.7f);
            measuredVelocity = (transform.position - lastMeasured) / .1f;
            lastMeasured = transform.position;
            sensor.AddObservation(measuredVelocity.x / 2f);
            sensor.AddObservation(measuredVelocity.z / 2f);
            sensor.AddObservation(lastTurn);
            sensor.AddObservation(move);
            memory.Record(transform.position, goal.magnitude);
            memory.Write(transform.position, heading, goal.magnitude, trail);
            foreach (float value in trail) sensor.AddObservation(value);
            if (!cnn)
            {
                SafetyBox.Measure(transform.position, heading, travel);
                System.Array.Copy(stacked, SafetyBox.Directions, stacked, 0, 2 * SafetyBox.Directions);
                for (int i = 0; i < travel.Length; i++) stacked[2 * SafetyBox.Directions + i] = travel[i] / SafetyBox.Range;
                foreach (float value in stacked) sensor.AddObservation(value);
            }
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            if (!hasDecided) return;
            lastTurn = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
            move = actions.DiscreteActions[0];
            heading = Quaternion.Euler(0f, lastTurn * 120f * Time.fixedDeltaTime, 0f) * heading;
            Vector3 next = transform.position + heading * speed * Time.fixedDeltaTime;
            if (move == 1 && !SafetyBox.Blocked(next)) transform.position = next;
            float distance = course.RemainingDistance(transform.position);
            AddReward(.1f * (remaining - distance) - 1f / MaxStep);
            remaining = distance;
            if (Vector3.Distance(transform.position, course.GoalPosition) <= 1f)
            {
                AddReward(1f);
                EndEpisode();
            }
        }
    }
}
