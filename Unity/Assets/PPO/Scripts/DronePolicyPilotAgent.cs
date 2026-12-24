using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Opt-in training/inference feasibility probe; never used by the warehouse.
    /// Turn is clockwise about Unity +Y; branch 0 waits and branch 1 moves.
    /// Dynamic episodes model STOP/restart delay and physical loaded contact.</summary>
    public sealed class DronePolicyPilotAgent : Agent
    {
        public const int VectorSize = 28, StackedSize = VectorSize + 3 * SafetyBox.Directions;
        public static string Contract => System.Environment.GetEnvironmentVariable("PPO_CONTRACT") ?? "shared_move_wait_v1";
        public static int ConfiguredVectorSize => Contract == "shared_move_wait_v2" ? 32
            : Contract == "shared_move_wait_v1" ? VectorSize : throw new System.ArgumentException("Unknown pilot contract");
        public IAvoidanceCourse course;
        public bool cnn;
        public AvoidanceArena dynamicArena;
        private readonly MoveWaitEpisode episode = new MoveWaitEpisode(
            System.Environment.GetEnvironmentVariable("PPO_REWARD_SCHEDULE") ?? "baseline");
        private bool freshDecision;
        private double lastObservationTime;
        private readonly RecoveryMemory recovery = new RecoveryMemory();
        private readonly float[] recoveryValues = new float[4];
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
            freshDecision = false;
            lastObservationTime = Time.fixedTimeAsDouble;
            if (dynamicArena) episode.Reset(remaining);
            measuredVelocity = Vector3.zero;
            lastMeasured = start;
            memory.Clear();
            recovery.Clear();
            System.Array.Clear(stacked, 0, stacked.Length);
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            hasDecided = true;
            freshDecision = true;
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
            double elapsed = Time.fixedTimeAsDouble - lastObservationTime;
            measuredVelocity = elapsed > 1e-6 ? (transform.position - lastMeasured) / (float)elapsed : Vector3.zero;
            lastObservationTime = Time.fixedTimeAsDouble;
            lastMeasured = transform.position;
            sensor.AddObservation(measuredVelocity.x / 2f);
            sensor.AddObservation(measuredVelocity.z / 2f);
            sensor.AddObservation(lastTurn);
            sensor.AddObservation(move);
            memory.Record(transform.position, goal.magnitude);
            memory.Write(transform.position, heading, goal.magnitude, trail);
            foreach (float value in trail) sensor.AddObservation(value);
            if (Contract == "shared_move_wait_v2")
            {
                recovery.Record(transform.position, heading, Time.fixedTimeAsDouble, goal.magnitude);
                recovery.Write(recoveryValues);
                foreach (float value in recoveryValues) sensor.AddObservation(value);
                episode.SetLoopWindow(recovery.LoopWindow);
            }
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
            if (dynamicArena)
            {
                DynamicAction(actions);
                return;
            }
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
        private void DynamicAction(ActionBuffers actions)
        {
            float seconds = Time.fixedDeltaTime;
            if (freshDecision)
            {
                lastTurn = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
                move = actions.DiscreteActions[0];
                episode.Choose(move);
                // One 100 ms turn budget per decision, including while waiting.
                heading = Quaternion.Euler(0f, lastTurn * 120f * .1f, 0f) * heading;
                freshDecision = false;
            }
            Vector3 previous = transform.position;
            dynamicArena.Traffic.Advance(seconds);
            Vector3 next = previous + heading * speed * seconds;
            bool rejected = episode.CanMove && SafetyBox.Blocked(next);
            if (episode.CanMove && !rejected) transform.position = next;
            remaining = course.RemainingDistance(transform.position);
            AddReward(episode.Advance(seconds, remaining, rejected, Vector3.Distance(previous, transform.position) > 1e-6f));
            bool contact = dynamicArena.Traffic.Contact(previous, transform.position);
            bool arrived = Vector3.Distance(transform.position, course.GoalPosition) <= 1f;
            if (!contact && !arrived && !episode.TimedOut) return;
            var outcome = contact ? AvoidanceOutcome.Contact : arrived ? AvoidanceOutcome.Goal : AvoidanceOutcome.Timeout;
            AddReward(episode.Finish(outcome));
            var stats = Academy.Instance.StatsRecorder;
            stats.Add("Avoidance/ElapsedSeconds", episode.Elapsed);
            stats.Add("Avoidance/WaitingSeconds", episode.WaitingSeconds);
            stats.Add("Avoidance/RejectedActions", episode.Rejections);
            stats.Add("Reward/Time", episode.TimeReward);
            stats.Add("Reward/Progress", episode.ProgressReward);
            stats.Add("Reward/Rejection", episode.RejectionReward);
            stats.Add("Reward/Loop", episode.LoopReward);
            stats.Add("Reward/Terminal", episode.TerminalReward);
            course.RecordOutcome(outcome, episode.Rejections);
            EndEpisode();
        }
    }
}
