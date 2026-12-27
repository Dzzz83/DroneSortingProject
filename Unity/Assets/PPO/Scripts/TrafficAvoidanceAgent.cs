using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Round 7 ("traffic_v1"): steering agent at 0.6-2.0 m/s among moving obstacles.
    /// One continuous action, a turn rate; speed is fixed per episode. Follows the ROS rules: no
    /// motion while anything is inside the safety box, a short restart after every stop, and a
    /// mover can hit a stopped drone, which ends the episode.
    /// ROS counterpart: drone_sorting/mapping/ppo_traffic.py.
    /// </summary>
    public class TrafficAvoidanceAgent : Agent
    {
        public const string BehaviorNameValue = "TrafficAvoidance";
        public const int ObservationSize = TrafficSensing.Size + 5 + TrailMemory.Size;
        public const float MinSpeed = 0.6f, MaxSpeed = 2f;

        public AvoidanceArena course;

        public float maxTurnRateDegrees = 120f;
        public float goalRadius = 1f;
        public float progressRewardScale = 0.1f;
        public float blockedPenalty = 0.02f;
        public float contactPenalty = 4f;
        public float startHeadingNoise = 90f;
        private const int PinnedLimit = 250; // 5 s, which costs about as much as a contact
        private const int RestartSteps = 4; // 80 ms: STOP, acknowledgement, restart

        private readonly TrafficSensing sensing = new TrafficSensing();
        private readonly float[] sensed = new float[TrafficSensing.Size];
        private readonly TrailMemory memory = new TrailMemory();
        private readonly float[] remembered = new float[TrailMemory.Size];
        private Vector3 heading = Vector3.forward;
        private float speed, previousRemaining, lastTurn, stale, lag;
        private int blockedSteps, restart, pinned;
        private bool hasDecided; // hold still until the first decision, for repeatable evaluation

        public override void OnEpisodeBegin()
        {
            course.BeginEpisode(out Vector3 start, out Vector3 goal);
            transform.position = start;
            Vector3 toGoal = goal - start;
            toGoal.y = 0f;
            heading = Quaternion.Euler(0f, Random.Range(-startHeadingNoise, startHeadingNoise), 0f) * toGoal.normalized;
            // Round 7 practised 1.5-2 m/s most and was then hit at 1.2, so Round 8 covers the range evenly.
            speed = Random.value < 0.3f ? Random.Range(1.5f, MaxSpeed) : Random.Range(MinSpeed, MaxSpeed);
            // Live positions are up to a capture old, and ROS corrects for that only roughly.
            stale = Random.Range(0f, 0.15f);
            lag = stale + Random.Range(-0.05f, 0.05f);
            previousRemaining = course.RemainingDistance(start);
            lastTurn = 0f;
            blockedSteps = restart = pinned = 0;
            memory.Clear();
            hasDecided = false;
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            hasDecided = true;
            Vector3 p = transform.position;
            sensing.Write(p, heading, speed, course.Vehicles.Boxes, stale, lag, sensed);
            foreach (float value in sensed) sensor.AddObservation(value);

            Vector3 toGoal = course.GoalPosition - p;
            toGoal.y = 0f;
            float bearing = Vector3.SignedAngle(heading, toGoal, Vector3.up) * Mathf.Deg2Rad;
            sensor.AddObservation(Mathf.Sin(bearing));
            sensor.AddObservation(Mathf.Cos(bearing));
            sensor.AddObservation(Mathf.Clamp01(toGoal.magnitude / 20f));
            sensor.AddObservation(Mathf.InverseLerp(MinSpeed, MaxSpeed, speed));
            sensor.AddObservation(lastTurn);

            memory.Record(p, toGoal.magnitude);
            memory.Write(p, heading, toGoal.magnitude, remembered);
            foreach (float value in remembered) sensor.AddObservation(value);
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            if (!hasDecided) return;
            float dt = Time.fixedDeltaTime;
            lastTurn = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
            heading = Quaternion.Euler(0f, lastTurn * maxTurnRateDegrees * dt, 0f) * heading;
            heading.y = 0f;
            heading.Normalize();

            Vector3 from = transform.position, next = from + heading * speed * dt;
            course.Vehicles.Advance(from, dt);
            // ROS approves the sweep from where the drone is, so an intruder pins it in place.
            bool intruder = course.Vehicles.Blocked(from);
            pinned = intruder ? pinned + 1 : 0;
            bool refused = intruder || course.Vehicles.Blocked(next) || SafetyBox.Blocked(next);
            if (refused) restart = RestartSteps;
            bool moved = !refused && restart-- <= 0;
            if (moved) transform.position = next;
            else next = from;

            if (course.Vehicles.Contact(from, next))
            {
                AddReward(-contactPenalty);
                course.RecordOutcome(AvoidanceOutcome.Contact, blockedSteps);
                EndEpisode();
                return;
            }
            if (refused)
            {
                blockedSteps++;
                AddReward(-blockedPenalty);
            }
            else if (moved)
            {
                float remaining = course.RemainingDistance(next);
                AddReward(progressRewardScale * (previousRemaining - remaining));
                previousRemaining = remaining;
            }

            // A vehicle that parks inside the margin never leaves, and minutes of refusals would drown every other reward.
            if (pinned >= PinnedLimit)
            {
                Academy.Instance.StatsRecorder.Add("Avoidance/PinnedTrips", 1f, StatAggregationMethod.Sum);
                course.RecordOutcome(AvoidanceOutcome.Timeout, blockedSteps);
                EndEpisode();
                return;
            }

            Vector3 toGoal = course.GoalPosition - next;
            toGoal.y = 0f;
            if (toGoal.magnitude <= goalRadius)
            {
                course.RecordOutcome(AvoidanceOutcome.Goal, blockedSteps);
                AddReward(1f);
                EndEpisode();
                return;
            }
            AddReward(-1f / MaxStep);
            if (StepCount >= MaxStep - 1) course.RecordOutcome(AvoidanceOutcome.Timeout, blockedSteps);
        }
    }
}
