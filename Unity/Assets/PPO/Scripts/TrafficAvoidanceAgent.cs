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
        public float contactPenalty = 8f;
        public float threatPenalty = 0.04f; // per 20 ms, at most, in the path of a mover
        private const float ThreatSeconds = 4f;
        public float startHeadingNoise = 90f;
        private const int PinnedLimit = 250; // 5 s
        private const float DrillAfterSeconds = 5f; // of a parked truck, or DrillSteps in all
        private const int DrillSteps = 2000;
        private const int StuckLimit = 750; // 15 s of refusals without a break
        private const int RestartSteps = 4; // 80 ms: STOP, acknowledgement, restart

        private readonly TrafficSensing sensing = new TrafficSensing();
        private readonly float[] sensed = new float[TrafficSensing.Size];
        private readonly TrailMemory memory = new TrailMemory();
        private readonly float[] remembered = new float[TrailMemory.Size];
        private Vector3 heading = Vector3.forward;
        private float speed, previousRemaining, lastTurn, stale, lag;
        private int blockedSteps, restart, pinned, stuck, threatened;
        private bool hasDecided; // hold still until the first decision, for repeatable evaluation

        public override void OnEpisodeBegin()
        {
            course.BeginEpisode(out Vector3 start, out Vector3 goal);
            transform.position = start;
            Vector3 toGoal = goal - start;
            toGoal.y = 0f;
            float noise = course.drill ? startHeadingNoise * 0.4f : startHeadingNoise;
            heading = Quaternion.Euler(0f, Random.Range(-noise, noise), 0f) * toGoal.normalized;
            // Round 7 practised 1.5-2 m/s most and was then hit at 1.2, so Round 8 covers the range evenly.
            // Round 9 was then weak at 1.2 and 1.4, so half the trips are now near those.
            float pace = Random.value;
            speed = pace < 0.5f ? Random.Range(1.1f, 1.5f) : pace < 0.75f ? Random.Range(1.5f, MaxSpeed) : Random.Range(MinSpeed, MaxSpeed);
            // Live positions are up to a capture old, and ROS corrects for that only roughly.
            stale = Random.Range(0f, 0.15f);
            lag = stale + Random.Range(-0.05f, 0.05f);
            previousRemaining = course.RemainingDistance(start);
            lastTurn = 0f;
            blockedSteps = restart = pinned = stuck = threatened = 0;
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
            stuck = refused ? stuck + 1 : 0;
            bool moved = !refused && restart-- <= 0;
            if (moved) transform.position = next;
            else next = from;

            if (course.Vehicles.Contact(from, next))
            {
                AddReward(-contactPenalty);
                Record(AvoidanceOutcome.Contact);
                EndEpisode();
                return;
            }
            float threat = course.Vehicles.Threat(next, ThreatSeconds);
            if (threat > 0f) threatened++;
            AddReward(-threatPenalty * threat);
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
                AddReward(blockedPenalty * PinnedLimit - contactPenalty); // as much as a contact in all
                Record(AvoidanceOutcome.Timeout);
                EndEpisode();
                return;
            }

            if (stuck >= StuckLimit)
            {
                Record(AvoidanceOutcome.Timeout);
                EndEpisode();
                return;
            }

            Vector3 toGoal = course.GoalPosition - next;
            toGoal.y = 0f;
            if (toGoal.magnitude <= goalRadius)
            {
                Record(AvoidanceOutcome.Goal);
                AddReward(1f);
                EndEpisode();
                return;
            }
            AddReward(-1f / MaxStep);
            if (course.drill && (StepCount >= DrillSteps || course.Vehicles.TruckParkedSeconds >= DrillAfterSeconds))
            {
                Academy.Instance.StatsRecorder.Add("Drill/Contact", 0f);
                EpisodeInterrupted(); // not a failure: the value estimate stands in for the rest of the trip
                return;
            }
            if (StepCount >= MaxStep - 1) Record(AvoidanceOutcome.Timeout);
        }

        private void Record(AvoidanceOutcome outcome)
        {
            course.RecordOutcome(outcome, blockedSteps);
            var stats = Academy.Instance.StatsRecorder;
            stats.Add("Avoidance/ThreatSeconds", threatened * Time.fixedDeltaTime);
            if (course.drill)
            {
                stats.Add("Drill/Contact", outcome == AvoidanceOutcome.Contact || pinned >= PinnedLimit ? 1f : 0f);
                return;
            }
            if (!course.mission) return;
            string pace = speed < 1.5f ? "Mission/Slow" : "Mission/Fast";
            stats.Add(pace + "Goal", outcome == AvoidanceOutcome.Goal ? 1f : 0f);
            stats.Add(pace + "Contact", outcome == AvoidanceOutcome.Contact ? 1f : 0f);
        }
    }
}
