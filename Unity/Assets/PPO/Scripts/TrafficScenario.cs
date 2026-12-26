using System;
using System.Collections.Generic;
using UnityEngine;
using Random = UnityEngine.Random;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Forklifts and people for one training episode. They follow fixed paths and never react to
    /// the drone once under way. Round 8 adds the warehouse's timed traffic (CrossingPrediction,
    /// DynamicForklift, DoorCrossing): lanes across the route entered to meet the drone, trucks that
    /// turn into the lane, and people who walk, creep or stand. Movers are plain boxes tested by
    /// arithmetic, not colliders, so physics never has to sync.
    /// </summary>
    public sealed class TrafficScenario
    {
        private enum Trigger { Distance, Heading, Route, Never }

        private sealed class Mover
        {
            // Travel starts along Out; with a Radius it turns a quarter circle into Along.
            public Vector3 From, Out, Along, Position, Velocity, Facing, Meet, Ahead;
            public float Long, Wide, High, Radius, Length, ReverseLength, Speed, MaxSpeed, Hold, Paused, Progress, Limit;
            public bool Returns, Started, Outbound = true, FacesTravel = true;
            public Trigger Trigger;

            /// <summary>World-aligned half extents of the box as it now stands.</summary>
            public Vector3 Half => Extents(Facing);
            public Vector3 Extents(Vector3 facing) => new Vector3(Long * Mathf.Abs(facing.x) + Wide * Mathf.Abs(facing.z), High,
                Long * Mathf.Abs(facing.z) + Wide * Mathf.Abs(facing.x));

            public Vector3 At(float distance, out Vector3 facing)
            {
                facing = FacesTravel ? Out : Facing;
                if (Radius <= 0f) return From + Out * distance;
                float angle = Mathf.Min(distance / Radius, Mathf.PI * 0.5f);
                facing = Out * Mathf.Cos(angle) + Along * Mathf.Sin(angle);
                return From + Out * (Radius * Mathf.Sin(angle)) +
                    Along * (Radius * (1f - Mathf.Cos(angle)) + Mathf.Max(0f, distance - Radius * Mathf.PI * 0.5f));
            }

            /// <summary>Does a world-aligned box overlap this one as it stands, turned or not?</summary>
            public bool Overlaps(Vector3 lo, Vector3 hi)
            {
                Vector3 gap = (lo + hi) * 0.5f - Position, size = (hi - lo) * 0.5f, half = Half;
                if (Mathf.Abs(gap.x) >= half.x + size.x || Mathf.Abs(gap.y) >= half.y + size.y || Mathf.Abs(gap.z) >= half.z + size.z) return false;
                float x = Mathf.Abs(Facing.x), z = Mathf.Abs(Facing.z);
                return Mathf.Abs(gap.x * Facing.x + gap.z * Facing.z) < Long + size.x * x + size.z * z &&
                    Mathf.Abs(gap.z * Facing.x - gap.x * Facing.z) < Wide + size.x * z + size.z * x;
            }
        }

        private readonly List<Mover> movers = new List<Mover>();
        public readonly List<TrafficSensing.Box> Boxes = new List<TrafficSensing.Box>();
        private Func<Vector3, float> routeLength;
        private Vector3 previous, velocity;
        private float elapsed;
        public int Count => movers.Count;

        /// <param name="along">Points on a passable route, so traffic meets the drone where it flies.</param>
        /// <param name="remaining">Static route length to the goal, for traffic timed along the route.</param>
        public void Reset(Vector3 start, Vector3 goal, float floor, Func<float, Vector3> along, Func<Vector3, float> remaining)
        {
            movers.Clear();
            routeLength = remaining;
            previous = start;
            velocity = Vector3.zero;
            elapsed = 0f;
            float roll = Random.value;
            int count = roll < 0.1f ? 0 : roll < 0.35f ? 1 : roll < 0.7f ? 2 : 3;
            for (int tries = 0; movers.Count < count && tries < 30; tries++)
            {
                float at = Random.Range(0.2f, 0.9f);
                Vector3 meet = along(at);
                Vector3 ahead = along(Mathf.Min(1f, at + 0.08f)) - along(Mathf.Max(0f, at - 0.08f));
                ahead.y = 0f;
                if (ahead.sqrMagnitude < 0.01f) continue;
                // The yard's traffic is square to the course; keep boxes world-aligned like it.
                ahead = Mathf.Abs(ahead.x) > Mathf.Abs(ahead.z) ? Vector3.right * Mathf.Sign(ahead.x) : Vector3.forward * Mathf.Sign(ahead.z);
                Vector3 side = Vector3.Cross(Vector3.up, ahead) * (Random.value < 0.5f ? 1f : -1f);
                bool forklift = Random.value < 0.75f;
                var m = new Mover { Meet = meet, Ahead = ahead };
                // The yard's forklift box is 9.1 x 5.5 x 4.5 m; most of these are about that size.
                float scale = Random.value < 0.65f ? Random.Range(0.85f, 1.1f) : Random.Range(0.25f, 0.85f);
                m.Long = forklift ? 4.55f * scale : Random.Range(0.25f, 0.4f);
                m.Wide = forklift ? 2.75f * scale : Random.Range(0.25f, 0.4f);
                m.High = (forklift ? Random.Range(2.2f, 4.6f) : Random.Range(1.6f, 3.4f)) * 0.5f; // a raised flag reaches flight height
                m.Speed = m.MaxSpeed = forklift ? Random.Range(0.8f, 2.6f) : Random.Range(0.3f, 1.5f);
                m.Hold = Random.Range(0f, 6f);
                m.Returns = Random.value < 0.6f;
                m.Limit = Random.Range(8f, 24f);

                float kind = Random.value;
                if (kind < 0.35f) Oncoming(m, side);
                else if (forklift && kind < 0.6f) Turning(m, side);
                else if (!forklift && kind < 0.55f) Standing(m, side);
                else Crossing(m, side);

                m.From.y = floor + m.High;
                m.Position = m.From;
                Vector3 end = m.At(m.Length, out Vector3 endFacing);
                Vector3 half = m.Half, endHalf = m.Extents(endFacing);
                // Never start on the drone, and never park where it has to finish.
                if (Gap(start, m.From, half) < 5f || Gap(goal, end, endHalf) < 4f || Gap(goal, m.From, half) < 4f) continue;
                bool timed = m.Trigger == Trigger.Heading || m.Trigger == Trigger.Route;
                if (timed && (OnRoute(end, endHalf, along) ||
                    (m.ReverseLength > 0f && OnRoute(m.From - m.Out * m.ReverseLength, half, along)))) continue;
                if (m.Trigger == Trigger.Never && OnRoute(m.From, half, along) && Random.value < 0.5f) continue;
                // Waiting in the way is fair only if flying the route makes it leave.
                if (m.Trigger == Trigger.Heading && OnRoute(m.From, half, along)) m.Trigger = Trigger.Route;
                movers.Add(m);
            }
            Publish();
        }

        /// <summary>Round 7's traffic: a straight line, mostly head-on, set off by distance.</summary>
        private static void Oncoming(Mover m, Vector3 side)
        {
            bool crossing = Random.value < 0.25f;
            m.Out = m.Facing = crossing ? side : -m.Ahead * (Random.value < 0.85f ? 1f : -1f);
            float before = m.Long + Random.Range(3f, 12f);
            m.From = m.Meet + (crossing ? Vector3.zero : side * Random.Range(0f, 5f)) - m.Out * before;
            m.Length = before + Random.Range(3f, 12f);
            m.Trigger = Trigger.Distance;
            if (Random.value < 0.2f) m.Limit = float.PositiveInfinity;
        }

        /// <summary>A lane across the route, entered to meet the drone, as the first yard forklift and the worker.</summary>
        private static void Crossing(Mover m, Vector3 side)
        {
            m.Out = m.Facing = side;
            float before = Random.value < 0.4f ? Random.Range(0f, 4f) : Random.Range(4f, 14f);
            m.From = m.Meet - side * before;
            m.Length = before + m.Long + Random.Range(2f, 10f);
            if (Random.value < 0.4f) m.ReverseLength = m.Long + Random.Range(2f, 10f);
            Timed(m);
        }

        /// <summary>Drives at the drone, then turns into a lane across the route, as the second yard forklift.</summary>
        private static void Turning(Mover m, Vector3 side)
        {
            m.Out = m.Facing = -m.Ahead;
            m.Along = side;
            m.Radius = Random.Range(3f, 5f);
            float before = m.Radius + Random.Range(-1f, 8f);
            m.From = m.Meet + m.Ahead * m.Radius - side * before;
            m.Length = m.Radius * Mathf.PI * 0.5f + Mathf.Max(0f, before - m.Radius) + m.Long + Random.Range(2f, 8f);
            m.Returns = false;
            Timed(m);
        }

        private static void Standing(Mover m, Vector3 side)
        {
            m.Out = m.Facing = side;
            m.From = m.Meet + side * Random.Range(-4f, 4f);
            m.Trigger = Trigger.Never;
        }

        private static void Timed(Mover m)
        {
            m.Trigger = Random.value < 0.5f ? Trigger.Heading : Trigger.Route;
            m.Limit = Random.Range(3f, 7f); // seconds before the drone is due; the warehouse uses 6
        }

        public void Advance(Vector3 drone, float dt)
        {
            elapsed = Mathf.Min(0.32f, elapsed + dt);
            velocity = Vector3.Lerp(velocity, (drone - previous) / dt, dt / elapsed);
            bool moving = drone != previous;
            previous = drone;
            foreach (Mover m in movers)
            {
                m.Velocity = Vector3.zero;
                if (!m.Started)
                {
                    m.Started = m.Trigger == Trigger.Distance ? Flat(drone, m.Position) <= m.Limit
                        : m.Trigger != Trigger.Never && moving && Due(m, drone);
                    continue;
                }
                if (m.Paused > 0f) { m.Paused -= dt; continue; }
                float target = m.Outbound ? m.Length : 0f;
                m.Progress = Mathf.MoveTowards(m.Progress, target, (m.Outbound ? m.Speed : m.MaxSpeed) * dt);
                Vector3 at = m.At(m.Progress, out Vector3 facing);
                m.Velocity = (at - m.Position) / dt;
                m.Position = at;
                m.Facing = facing;
                if (m.Progress != target) continue;
                m.Paused = m.Returns && m.Outbound ? m.Hold : float.PositiveInfinity;
                m.Outbound = false;
            }
            Publish();
        }

        /// <summary>CrossingPrediction's rule: leave once the drone is due, at the speed that meets it.</summary>
        private bool Due(Mover m, Vector3 drone)
        {
            float speed = new Vector2(velocity.x, velocity.z).magnitude;
            if (speed < 0.02f) return false;
            Vector3 lane = m.Radius > 0f ? m.Along : m.Out;
            float seconds, across = 0f;
            if (m.Trigger == Trigger.Route)
            {
                float metres = routeLength(drone) - routeLength(m.Meet);
                if (metres <= 0f || float.IsInfinity(metres) || float.IsNaN(metres)) return false;
                seconds = metres / speed;
            }
            else
            {
                float closing = Vector3.Dot(velocity, m.Ahead), gap = Vector3.Dot(m.Meet - drone, m.Ahead);
                if (closing < 0.02f || gap <= 0f) return false;
                seconds = gap / closing;
                across = Vector3.Dot(drone + velocity * seconds - m.Meet, lane);
            }
            if (seconds > m.Limit) return false;
            float begin = Vector3.Dot(m.From - m.Meet, lane) + m.Radius, reach = across - begin;
            float far = m.Radius > 0f ? m.Length - m.Radius * Mathf.PI * 0.5f : m.Length;
            if (reach > far + m.Long || reach < -m.ReverseLength - m.Long) return false;
            if (reach < 0f && m.ReverseLength > 0f)
            {
                m.Out = -m.Out;
                m.FacesTravel = false; // backs up without turning round
                m.Length = m.ReverseLength;
            }
            m.Speed = Mathf.Clamp((m.Radius * Mathf.PI * 0.5f + Mathf.Abs(reach)) / Mathf.Max(0.01f, seconds), 0.1f, m.MaxSpeed);
            return true;
        }

        /// <summary>Did the loaded drone itself (no margin) touch a mover during this step?</summary>
        public bool Contact(Vector3 from, Vector3 to)
        {
            LoadedTrainingContact.Bounds(to, out Vector3 lo, out Vector3 hi);
            foreach (Mover m in movers)
                if (m.Overlaps(lo, hi)) return true; // at most 9 cm between steps, so no sweep is needed
            return false;
        }

        public bool Blocked(Vector3 p)
        {
            SafetyBox.Rounded(p, out Vector3 lo, out Vector3 hi);
            foreach (Mover m in movers)
                if (m.Overlaps(lo, hi)) return true;
            return false;
        }

        private void Publish()
        {
            Boxes.Clear();
            foreach (Mover m in movers)
                Boxes.Add(new TrafficSensing.Box { Min = m.Position - m.Half, Max = m.Position + m.Half, Velocity = m.Velocity });
        }

        private static bool OnRoute(Vector3 centre, Vector3 half, Func<float, Vector3> along)
        {
            for (float f = 0f; f <= 1f; f += 0.02f)
                if (Gap(along(f), centre, half) < SafetyBox.HalfX + 0.3f) return true;
            return false;
        }

        private static float Gap(Vector3 p, Vector3 centre, Vector3 half) => new Vector2(
            Mathf.Max(0f, Mathf.Abs(p.x - centre.x) - half.x), Mathf.Max(0f, Mathf.Abs(p.z - centre.z) - half.z)).magnitude;

        private static float Flat(Vector3 a, Vector3 b) => new Vector2(a.x - b.x, a.z - b.z).magnitude;
    }
}
