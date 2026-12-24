using System;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Non-reactive training proxy, advanced by its arena before each action.
    /// Waypoints are world positions; a leg ends at rest before the next turn.</summary>
    public sealed class PilotObstacleMotion : MonoBehaviour, IObstacleVelocity
    {
        public Vector3[] Path { get; private set; } = Array.Empty<Vector3>();
        public Vector3 Previous { get; private set; }
        public float Speed { get; private set; }
        public float PauseSeconds { get; private set; }
        public Vector3 HalfSize { get; private set; }
        private Vector3 velocity;
        private int target;
        private float pause;

        public void ResetPath(Vector3[] path, Vector3 size, float speed, float pauseSeconds)
        {
            Path = path;
            Speed = speed;
            PauseSeconds = pauseSeconds;
            HalfSize = size * .5f;
            transform.localScale = size;
            transform.position = Previous = path[0];
            target = 1;
            pause = pauseSeconds;
            velocity = Vector3.zero;
        }

        public Vector3 VelocityAt(Vector3 worldPoint) => isActiveAndEnabled ? velocity : Vector3.zero;

        public void Advance(float seconds)
        {
            Previous = transform.position;
            velocity = Vector3.zero;
            if (!isActiveAndEnabled) return;
            if (pause > 0f) { pause = Mathf.Max(0f, pause - seconds); return; }
            Vector3 delta = Path[target] - transform.position;
            if (delta.magnitude <= Speed * seconds)
            {
                transform.position = Path[target];
                target = (target + 1) % Path.Length;
                pause = PauseSeconds;
                return;
            }
            velocity = delta.normalized * Speed;
            transform.position += velocity * seconds;
        }
    }
}
