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
    /// turn into the lane, and people who walk, creep or stand. Round 9 follows its 2026-12-27 rules: early
    /// arrivals, a fixed first pace with one correction, and starts set off by coming near the lane. Movers are plain boxes tested by
    /// arithmetic, not colliders, so physics never has to sync.
    /// </summary>
    public sealed class TrafficScenario
    {
        private enum Trigger { Distance, Heading, Route, Never, Scene }

        private sealed class Mover
        {
            // Travel starts along Out; with a Radius it turns a quarter circle into Along.
            public Vector3 From, Out, Along, Position, Velocity, Facing, Meet, Ahead;
            public float Long, Wide, High, Radius, Length, ReverseLength, Speed, MaxSpeed, Hold, Paused, Progress, Limit;
            // Timed traffic: seconds it passes ahead of the drone, a fixed first speed (0: computed), seconds before
            // the meeting at which that is corrected once (0: never), and how near the lane sets it off anyway.
            public float Early, FirstSpeed, Recheck, Near;
            public MissionLayout.Mover Source; // Trigger.Scene: the course's own traffic and its rules
            public CrossingPrediction Prediction, Tracking;
            public Vector3 Lane, Door;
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
        private Transform tracked;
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
                m.Speed = m.MaxSpeed = forklift ? Random.Range(0.8f, 2.8f) : Random.Range(0.3f, 1.5f);
                m.Hold = Random.Range(0f, 6f);
                m.Returns = Random.value < 0.4f; // the yard's trucks now stay where they end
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

        /// <summary>The course's own trucks and worker, as saved or, half the time, at another pace and warning.</summary>
        public void ResetMission(MissionLayout layout, Vector3 start, Transform drone, bool? asSaved = null)
        {
            movers.Clear();
            tracked = drone;
            previous = start;
            velocity = Vector3.zero;
            elapsed = 0f;
            TruckParkedSeconds = -1f;
            bool varied = asSaved.HasValue ? !asSaved.Value : Random.value < 0.5f;
            float workerPace = varied ? Random.Range(0.6f, 1.15f) : 1f;
            foreach (MissionLayout.Mover source in layout.map.movers)
            {
                float pace = source.worker ? workerPace : varied ? Random.Range(0.6f, 1.15f) : 1f;
                CrossingPrediction p = source.prediction;
                var m = new Mover
                {
                    Source = source, Trigger = Trigger.Scene, Radius = source.turnRadius, ReverseLength = source.reverseRange,
                    From = layout.ToArena(source.centre), High = source.half.y, MaxSpeed = source.speed * pace,
                    Out = source.turnRadius > 0f ? Vector3.back : Vector3.right * Mathf.Sign(source.travelX), Along = Vector3.right,
                    Length = source.turnRadius * Mathf.PI * 0.5f + Mathf.Abs(source.travelX - source.turnRadius) + source.exitDistance,
                    Prediction = new CrossingPrediction
                    {
                        leadSeconds = p.leadSeconds * (varied ? Random.Range(0.6f, 1.2f) : 1f), advanceSeconds = p.advanceSeconds,
                        initialSpeed = p.initialSpeed * pace, fallbackRadius = p.fallbackRadius, fallbackSeconds = p.fallbackSeconds,
                        approach = Array.ConvertAll(p.approach, layout.ToArena)
                    }
                };
                m.Long = source.turnRadius > 0f ? source.half.z : source.half.x;
                m.Wide = source.turnRadius > 0f ? source.half.x : source.half.z;
                m.Facing = m.Out;
                m.Position = m.From;
                Vector2 lane = layout.ToArena(source.lane), door = layout.ToArena(source.door);
                m.Lane = source.worker ? new Vector3(lane.x, 0f, lane.y) : m.From;
                m.Door = new Vector3(door.x, 0f, door.y);
                movers.Add(m);
            }
            Publish();
        }

        private bool SceneSample(Mover m, CrossingPrediction p, float dt) => p.Due(tracked, dt, m.Lane, m.Lane.x + m.Source.travelX,
            m.Lane.z - m.Radius, m.MaxSpeed, m.Radius, m.Source.worker ? 0f : m.Half.x, m.Source.reverseRange, m.Source.worker);

        /// <summary>DynamicForklift and DoorCrossing: when to leave, how fast and which way.</summary>
        private bool SceneDue(Mover m, float dt)
        {
            CrossingPrediction p = m.Prediction;
            if (!SceneSample(m, p, dt))
            {
                if (!m.Source.worker || !float.IsPositiveInfinity(p.Eta) || p.LastStep == Vector2.zero || tracked.position.z >= m.Lane.z)
                    return false;
                Vector2 toDoor = new Vector2(m.Door.x - tracked.position.x, m.Door.z - tracked.position.z);
                if (toDoor.sqrMagnitude > m.Source.doorRadius * m.Source.doorRadius ||
                    (toDoor + p.LastStep).sqrMagnitude <= toDoor.sqrMagnitude) return false;
            }
            m.Speed = m.Source.worker ? m.MaxSpeed : p.LaunchSpeed;
            if (m.ReverseLength > 0f && p.CrossingX < m.From.x)
            {
                m.Out = -m.Out;
                m.FacesTravel = false;
                m.Length = m.ReverseLength;
            }
            if (!m.Source.worker && p.Eta > m.Source.recheckSeconds) m.Tracking = p.ContinueTracking();
            return true;
        }

        private void SceneCorrect(Mover m, float dt)
        {
            CrossingPrediction p = m.Tracking;
            if (!SceneSample(m, p, dt) || p.Eta > m.Source.recheckSeconds) return;
            m.Tracking = null;
            float straight = (m.FacesTravel ? 1f : -1f) * (p.CrossingX - (m.From.x + m.Radius));
            float left = m.Radius * Mathf.PI * 0.5f + straight - m.Progress, seconds = p.Eta - m.Prediction.advanceSeconds;
            if (straight >= 0f && left > 0f && seconds > 0f) m.Speed = Mathf.Clamp(left / seconds, 0.1f, m.MaxSpeed);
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
            m.Limit = Random.Range(3f, 9f); // seconds before the drone is due; the warehouse uses 5.5 and 8
            if (Random.value < 0.7f) m.Early = Random.Range(0f, 1f);
            if (Random.value < 0.4f) m.FirstSpeed = Random.Range(1f, 2.4f);
            if (Random.value < 0.7f) m.Recheck = Random.Range(2f, 5f);
            if (Random.value < 0.5f) m.Near = Random.Range(4f, 7f);
        }

        public void Advance(Vector3 drone, float dt)
        {
            elapsed = Mathf.Min(0.32f, elapsed + dt);
            velocity = Vector3.Lerp(velocity, (drone - previous) / dt, dt / elapsed);
            bool moving = drone != previous;
            if (TruckParkedSeconds >= 0f) TruckParkedSeconds += dt;
            previous = drone;
            foreach (Mover m in movers)
            {
                m.Velocity = Vector3.zero;
                if (!m.Started)
                {
                    m.Started = m.Trigger == Trigger.Scene ? SceneDue(m, dt) : m.Trigger == Trigger.Distance ? Flat(drone, m.Position) <= m.Limit
                        : m.Trigger != Trigger.Never && moving && Due(m, drone);
                    continue;
                }
                if (m.Tracking != null) SceneCorrect(m, dt);
                if (m.Recheck > 0f && moving) Correct(m, drone);
                if (m.Paused > 0f) { m.Paused -= dt; continue; }
                float target = m.Outbound ? m.Length : 0f;
                m.Progress = Mathf.MoveTowards(m.Progress, target, (m.Outbound ? m.Speed : m.MaxSpeed) * dt);
                Vector3 at = m.At(m.Progress, out Vector3 facing);
                m.Velocity = (at - m.Position) / dt;
                m.Position = at;
                m.Facing = facing;
                if (m.Progress != target) continue;
                m.Paused = m.Returns && m.Outbound ? m.Hold : float.PositiveInfinity;
                if (m.Source != null && m.Radius > 0f) TruckParkedSeconds = 0f;
                m.Outbound = false;
            }
            Publish();
        }

        /// <summary>CrossingPrediction's rule: leave once the drone is due, at the speed that meets it, or when a
        /// detour brings it near the lane.</summary>
        private bool Due(Mover m, Vector3 drone)
        {
            float turn = m.Radius * Mathf.PI * 0.5f, far = m.Length - turn;
            Vector3 lane = m.Radius > 0f ? m.Along : m.Out;
            float begin = Vector3.Dot(m.From - m.Meet, lane) + m.Radius;
            bool expected = Meeting(m, drone, out float seconds, out float across);
            float reach = across - begin;
            if (!expected || reach > far + m.Long || reach < -m.ReverseLength - m.Long)
            {
                if (m.Near <= 0f) return false;
                Vector3 gap = m.Meet - drone;
                gap.y = 0f;
                reach = Mathf.Clamp(-Vector3.Dot(gap, lane) - begin, -m.ReverseLength, far);
                gap += lane * (begin + reach);
                if (gap.magnitude > m.Near || Vector3.Dot(gap, velocity) <= 0f || Vector3.Dot(gap, m.Ahead) <= 0f) return false;
                m.Speed = Mathf.Clamp((turn + Mathf.Abs(reach)) / 10f, 0.1f, m.MaxSpeed);
            }
            else
            {
                if (seconds > m.Limit + m.Early) return false;
                m.Speed = m.FirstSpeed > 0f ? Mathf.Min(m.FirstSpeed, m.MaxSpeed)
                    : Mathf.Clamp((turn + Mathf.Abs(reach)) / Mathf.Max(0.01f, seconds - m.Early), 0.1f, m.MaxSpeed);
            }
            if (reach < 0f && m.ReverseLength > 0f)
            {
                m.Out = -m.Out;
                m.FacesTravel = false; // backs up without turning round
                m.Length = m.ReverseLength;
            }
            return true;
        }

        /// <summary>When and where along the lane the drone should cross it.</summary>
        private bool Meeting(Mover m, Vector3 drone, out float seconds, out float across)
        {
            seconds = across = 0f;
            float speed = new Vector2(velocity.x, velocity.z).magnitude;
            if (speed < 0.02f) return false;
            if (m.Trigger == Trigger.Route)
            {
                float metres = routeLength(drone) - routeLength(m.Meet);
                if (metres <= 0f || float.IsInfinity(metres) || float.IsNaN(metres)) return false;
                seconds = metres / speed;
                return true;
            }
            float closing = Vector3.Dot(velocity, m.Ahead), gap = Vector3.Dot(m.Meet - drone, m.Ahead);
            if (closing < 0.02f || gap <= 0f) return false;
            seconds = gap / closing;
            Vector3 lane = m.Radius > 0f ? m.Along : m.FacesTravel ? m.Out : -m.Out; // the same way after backing up
            across = Vector3.Dot(drone + velocity * seconds - m.Meet, lane);
            return true;
        }

        /// <summary>DynamicForklift.AdjustSpeed: one change of pace on the way, from a fresh estimate.</summary>
        private void Correct(Mover m, Vector3 drone)
        {
            if (!Meeting(m, drone, out float seconds, out float across) || seconds > m.Recheck) return;
            m.Recheck = 0f;
            Vector3 lane = m.Radius > 0f ? m.Along : m.FacesTravel ? m.Out : -m.Out;
            float reach = across - Vector3.Dot(m.From - m.Meet, lane) - m.Radius;
            if (!m.FacesTravel) reach = -reach;
            float left = m.Radius * Mathf.PI * 0.5f + reach - m.Progress;
            seconds -= m.Early;
            if (reach >= 0f && left > 0f && seconds > 0f) m.Speed = Mathf.Clamp(left / seconds, 0.1f, m.MaxSpeed);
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

        /// <summary>Seconds since the course's turning truck reached its end; negative until then.</summary>
        public float TruckParkedSeconds { get; private set; }

        /// <summary>0 when no mover, at its present velocity, reaches the safety box at p within `seconds`, rising
        /// to 1 as one does. It is meant to pay for leaving a truck's path early: ROS's supervisor
        /// (movement_safety.Traffic) looks only 1.25 s ahead, too late for a slow drone to step aside.</summary>
        public float Threat(Vector3 p, float seconds)
        {
            SafetyBox.Rounded(p, out Vector3 lo, out Vector3 hi);
            float nearest = seconds;
            foreach (Mover m in movers)
            {
                if (m.Velocity == Vector3.zero) continue;
                for (float t = 0.25f; t < nearest; t += 0.25f)
                    if (m.Overlaps(lo - m.Velocity * t, hi - m.Velocity * t)) nearest = t;
            }
            return 1f - nearest / seconds;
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
