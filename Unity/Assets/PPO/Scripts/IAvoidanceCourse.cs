using UnityEngine;

namespace DroneSorting.PPO
{
    public enum AvoidanceOutcome { Goal, Timeout, Contact }

    /// <summary>
    /// What a DroneAvoidanceAgent flies in: gives each episode a start and goal, and
    /// hears how it ended. Implemented by the training arena and the warehouse demo.
    /// </summary>
    public interface IAvoidanceCourse
    {
        /// <summary>Set up the next episode.</summary>
        void BeginEpisode(out Vector3 start, out Vector3 goal);

        Vector3 GoalPosition { get; }

        /// <summary>Distance left to the goal, along a passable route when the course knows one.</summary>
        float RemainingDistance(Vector3 position);

        /// <param name="blockedSteps">Physics steps spent held by the safety box.</param>
        void RecordOutcome(AvoidanceOutcome outcome, int blockedSteps);
    }
}
