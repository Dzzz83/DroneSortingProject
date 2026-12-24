using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Forklifts and people for one training episode. They follow fixed lines, never react to the
    /// drone, and mostly set off as it approaches, as DynamicForklift does in the warehouse yard.
    /// Movers are plain boxes tested by arithmetic, not colliders, so physics never has to sync.
    /// </summary>
    public sealed class TrafficScenario
    {
        private sealed class Mover
        {
            public Vector3 From, To, Half, Position, Previous, Velocity;
            public float Speed, TriggerDistance, Hold, Paused;
            public bool Returns, Started, Outbound;
        }

        private readonly List<Mover> movers = new List<Mover>();
        public readonly List<TrafficSensing.Box> Boxes = new List<TrafficSensing.Box>();
        public int Count => movers.Count;

        /// <param name="along">Points on a passable route, so traffic meets the drone where it flies.</param>
        public void Reset(Vector3 start, Vector3 goal, float floor, System.Func<float, Vector3> along)
        {
            movers.Clear();
            float roll = Random.value;
            int count = roll < 0.1f ? 0 : roll < 0.5f ? 1 : roll < 0.9f ? 2 : 3;
            for (int tries = 0; movers.Count < count && tries < 30; tries++)
            {
                float at = Random.Range(0.2f, 0.85f);
                Vector3 meet = along(at);
                Vector3 ahead = along(Mathf.Min(1f, at + 0.08f)) - along(Mathf.Max(0f, at - 0.08f));
                ahead.y = 0f;
                if (ahead.sqrMagnitude < 0.01f) continue;
                // The yard's traffic is square to the course; keep boxes world-aligned like it.
                ahead = Mathf.Abs(ahead.x) > Mathf.Abs(ahead.z) ? Vector3.right * Mathf.Sign(ahead.x) : Vector3.forward * Mathf.Sign(ahead.z);
                Vector3 side = Vector3.Cross(Vector3.up, ahead) * (Random.value < 0.5f ? 1f : -1f);
                bool forklift = Random.value < 0.75f;
                bool crossing = Random.value < 0.35f; // meeting one head-on is the hardest
                Vector3 line = crossing ? side : -ahead * (Random.value < 0.85f ? 1f : -1f);
                // The yard's forklift box is 9.1 x 5.5 x 4.5 m; half of these are about that size.
                float scale = Random.value < 0.65f ? Random.Range(0.85f, 1.1f) : Random.Range(0.25f, 0.85f);
                float length = forklift ? 9.1f * scale : 0.5f, width = forklift ? 5.5f * scale : 0.5f;
                float height = forklift ? Random.Range(2.2f, 4.6f) : Random.Range(1.6f, 2f);
                bool lengthOnX = Mathf.Abs(line.x) > 0.5f;
                float before = length / 2f + Random.Range(3f, 12f), after = Random.Range(3f, 12f);
                Vector3 offset = crossing ? Vector3.zero : side * Random.Range(0f, 5f);
                var m = new Mover
                {
                    Half = new Vector3(lengthOnX ? length : width, height, lengthOnX ? width : length) * 0.5f,
                    From = meet + offset - line * before, To = meet + offset + line * after,
                    Speed = forklift ? Random.Range(0.8f, 2f) : Random.Range(0.6f, 1.5f),
                    TriggerDistance = Random.value < 0.2f ? float.PositiveInfinity : Random.Range(8f, 24f),
                    Hold = Random.Range(0f, 6f), Returns = Random.value < 0.6f, Outbound = true,
                };
                m.From.y = m.To.y = floor + m.Half.y;
                // Never start on the drone, and never park where it has to finish.
                if (Gap(start, m.From, m.Half) < 5f || Gap(goal, m.To, m.Half) < 4f || Gap(goal, m.From, m.Half) < 4f) continue;
                m.Position = m.Previous = m.From;
                movers.Add(m);
            }
            Publish();
        }

        public void Advance(Vector3 drone, float dt)
        {
            foreach (Mover m in movers)
            {
                m.Previous = m.Position;
                m.Velocity = Vector3.zero;
                if (!m.Started)
                {
                    m.Started = Flat(drone, m.Position) <= m.TriggerDistance;
                    continue;
                }
                if (m.Paused > 0f) { m.Paused -= dt; continue; }
                Vector3 target = m.Outbound ? m.To : m.From, delta = target - m.Position;
                if (delta.magnitude <= m.Speed * dt)
                {
                    m.Position = target;
                    m.Paused = m.Returns ? m.Hold : float.PositiveInfinity;
                    m.Outbound = !m.Outbound;
                    continue;
                }
                m.Velocity = delta.normalized * m.Speed;
                m.Position += m.Velocity * dt;
            }
            Publish();
        }

        /// <summary>Did the loaded drone itself (no margin) touch a mover during this step?</summary>
        public bool Contact(Vector3 from, Vector3 to)
        {
            foreach (Mover m in movers)
                if (LoadedTrainingContact.Touches(from, to, m.Previous, m.Position, m.Half)) return true;
            return false;
        }

        public bool Blocked(Vector3 p)
        {
            foreach (var box in Boxes)
                if (TrafficSensing.Overlaps(p, box)) return true;
            return false;
        }

        private void Publish()
        {
            Boxes.Clear();
            foreach (Mover m in movers)
                Boxes.Add(new TrafficSensing.Box { Min = m.Position - m.Half, Max = m.Position + m.Half, Velocity = m.Velocity });
        }

        private static float Gap(Vector3 p, Vector3 centre, Vector3 half) => new Vector2(
            Mathf.Max(0f, Mathf.Abs(p.x - centre.x) - half.x), Mathf.Max(0f, Mathf.Abs(p.z - centre.z) - half.z)).magnitude;

        private static float Flat(Vector3 a, Vector3 b) => new Vector2(a.x - b.x, a.z - b.z).magnitude;
    }
}
