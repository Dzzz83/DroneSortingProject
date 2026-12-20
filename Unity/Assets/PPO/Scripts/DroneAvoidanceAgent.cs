using Unity.MLAgents;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Sensors;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Horizontal steering agent flying the loaded drone's real safety box (see SafetyBox).
    /// Observes how far that box can travel in 16 directions, the goal bearing and distance,
    /// its speed, last turn and what it remembers of the trip (TrailMemory). The single continuous action is a turn rate; speed is fixed
    /// per episode. A move the box does not allow is refused, as ROS refuses it: the drone
    /// holds position, is penalised, and may keep turning.
    /// ROS counterpart: ROS1/package/python/drone_sorting/mapping/ppo_planner.py.
    /// </summary>
    public class DroneAvoidanceAgent : Agent
    {
        public const string BehaviorNameValue = "DroneAvoidance";
        public const int ObservationSize = SafetyBox.Directions + 5 + TrailMemory.Size;

        public IAvoidanceCourse course;

        public float maxTurnRateDegrees = 120f;
        // The ROS constant-speed controller issues at most 0.024 m per 25 Hz tick (0.6 m/s).
        public float minSpeed = 0.3f;
        public float maxSpeed = 0.6f;
        public float goalRadius = 1.0f;
        public float progressRewardScale = 0.1f;
        public float blockedPenalty = 0.02f;
        // Demo overrides: 0 noise starts facing the goal; fixedSpeed > 0 replaces the random speed.
        public float startHeadingNoise = 90f;
        public float fixedSpeed = 0f;

        public float Speed => speed;
        public float LastTurn => lastTurn;
        public float[] Travel => travel;
        public int BlockedSteps { get; private set; }

        private readonly float[] travel = new float[SafetyBox.Directions];
        private readonly TrailMemory memory = new TrailMemory();
        private readonly float[] remembered = new float[TrailMemory.Size];
        private Vector3 heading = Vector3.forward;
        private float speed = 0.4f;
        private float previousRemaining;
        private float lastTurn;
        // False until the policy has made its first decision this episode. Until then the
        // drone holds still, so an episode never inherits a stale action or a phase offset
        // from the shared decision clock; this keeps seeded evaluation repeatable.
        private bool hasDecided;

        public override void OnEpisodeBegin()
        {
            course.BeginEpisode(out Vector3 start, out Vector3 goal);
            transform.position = start;
            Vector3 toGoal = goal - start;
            toGoal.y = 0f;
            float noise = Random.Range(-startHeadingNoise, startHeadingNoise);
            heading = Quaternion.Euler(0f, noise, 0f) * toGoal.normalized;
            transform.rotation = Quaternion.LookRotation(heading, Vector3.up);
            speed = fixedSpeed > 0f ? fixedSpeed : Random.Range(minSpeed, maxSpeed);
            previousRemaining = course.RemainingDistance(start);
            lastTurn = 0f;
            BlockedSteps = 0;
            memory.Clear();
            hasDecided = false;
        }

        public override void CollectObservations(VectorSensor sensor)
        {
            hasDecided = true;
            WriteTravelObservations(sensor);
            WriteGoalObservations(sensor);
        }

        private void WriteTravelObservations(VectorSensor sensor)
        {
            SafetyBox.Measure(transform.position, heading, travel);
            foreach (float t in travel) sensor.AddObservation(t / SafetyBox.Range);
        }

        private void WriteGoalObservations(VectorSensor sensor)
        {
            Vector3 toGoal = course.GoalPosition - transform.position;
            toGoal.y = 0f;
            float bearing = Vector3.SignedAngle(heading, toGoal, Vector3.up) * Mathf.Deg2Rad;
            sensor.AddObservation(Mathf.Sin(bearing));
            sensor.AddObservation(Mathf.Cos(bearing));
            sensor.AddObservation(Mathf.Clamp01(toGoal.magnitude / 20f));
            sensor.AddObservation(Mathf.InverseLerp(minSpeed, maxSpeed, speed));
            sensor.AddObservation(lastTurn);

            WriteTripObservations(sensor, toGoal.magnitude);
        }

        private void WriteTripObservations(VectorSensor sensor, float goalDistance)
        {
            memory.Record(transform.position, goalDistance);
            memory.Write(transform.position, heading, goalDistance, remembered);
            foreach (float value in remembered) sensor.AddObservation(value);
        }

        public override void OnActionReceived(ActionBuffers actions)
        {
            if (!hasDecided) return;
            lastTurn = Mathf.Clamp(actions.ContinuousActions[0], -1f, 1f);
            bool moved = ApplySteering(lastTurn, Time.fixedDeltaTime, out Vector3 next);
            RewardMovement(moved, next);
            RewardEpisodeStep();
        }

        // Heading changes even when translation is refused by the loaded safety box.
        private bool ApplySteering(float turn, float dt, out Vector3 next)
        {
            heading = Quaternion.Euler(0f, turn * maxTurnRateDegrees * dt, 0f) * heading;
            heading.y = 0f;
            heading.Normalize();
            transform.rotation = Quaternion.LookRotation(heading, Vector3.up);

            next = transform.position + heading * speed * dt;
            if (SafetyBox.Blocked(next)) return false;
            transform.position = next;
            return true;
        }

        private void RewardMovement(bool moved, Vector3 next)
        {
            if (!moved)
            {
                BlockedSteps++;
                AddReward(-blockedPenalty);
            }
            else
            {
                float remaining = course.RemainingDistance(next);
                AddReward(progressRewardScale * (previousRemaining - remaining));
                previousRemaining = remaining;
            }
        }

        // Progress or blocked cost precedes terminal reward; successful steps pay no time cost.
        private void RewardEpisodeStep()
        {
            Vector3 toGoal = course.GoalPosition - transform.position;
            toGoal.y = 0f;
            if (toGoal.magnitude <= goalRadius)
            {
                course.RecordOutcome(AvoidanceOutcome.Goal, BlockedSteps);
                AddReward(1f);
                EndEpisode();
                return;
            }

            if (MaxStep > 0)
            {
                AddReward(-1f / MaxStep);
                if (StepCount >= MaxStep - 1) course.RecordOutcome(AvoidanceOutcome.Timeout, BlockedSteps);
            }
        }

        public override void Heuristic(in ActionBuffers actionsOut)
        {
            actionsOut.ContinuousActions.Array[0] = Input.GetAxis("Horizontal");
        }
    }
}
