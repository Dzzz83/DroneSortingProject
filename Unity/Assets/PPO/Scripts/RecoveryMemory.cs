using System;
using System.Collections.Generic;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>Decision-time measured history, matching mapping/ppo_recovery.py.
    /// Horizontal Unity X/Z metres, simulation seconds, clockwise heading radians.</summary>
    public sealed class RecoveryMemory
    {
        private struct Sample
        {
            public double time;
            public Vector2 position;
            public float heading;
            public double turn, path;
        }
        private readonly List<Sample> samples = new List<Sample>();
        private float best;
        private double progressTime;
        public void Clear() => samples.Clear();

        public void Record(Vector3 position, Vector3 heading, double now, float goalDistance)
        {
            float angle = Mathf.Atan2(heading.x, heading.z);
            if (!double.IsFinite(now) || !float.IsFinite(position.x) || !float.IsFinite(position.z)
                || !float.IsFinite(angle) || !float.IsFinite(goalDistance))
                throw new ArgumentException("Invalid recovery sample");
            if (samples.Count > 0 && now < samples[samples.Count - 1].time)
                throw new ArgumentException("Backward recovery time");
            if (samples.Count > 0 && now == samples[samples.Count - 1].time) return;
            if (samples.Count == 0 || goalDistance <= best - .5f)
            {
                best = goalDistance;
                progressTime = now;
            }
            var sample = new Sample { time = now, position = new Vector2(position.x, position.z), heading = angle };
            if (samples.Count > 0)
            {
                var previous = samples[samples.Count - 1];
                float delta = angle - previous.heading;
                sample.turn = previous.turn + Math.Atan2(Math.Sin(delta), Math.Cos(delta));
                sample.path = previous.path + Vector2.Distance(sample.position, previous.position);
            }
            samples.Add(sample);
            while (samples.Count > 2 && samples[1].time <= now - 30) samples.RemoveAt(0);
        }

        private List<Sample> Window(double seconds)
        {
            double cutoff = samples[samples.Count - 1].time - seconds;
            int index = 0;
            while (index < samples.Count - 1 && samples[index].time < cutoff) index++;
            var recent = samples.GetRange(index, samples.Count - index);
            if (index > 0 && recent[0].time > cutoff)
            {
                var left = samples[index - 1];
                var right = recent[0];
                double fraction = (cutoff - left.time) / (right.time - left.time);
                recent.Insert(0, new Sample { time = cutoff,
                    position = Vector2.Lerp(left.position, right.position, (float)fraction),
                    turn = left.turn + fraction * (right.turn - left.turn),
                    path = left.path + fraction * (right.path - left.path) });
            }
            return recent;
        }
        private static int Returns(List<Sample> recent)
        {
            var position = recent[recent.Count - 1].position;
            bool anchored = false, away = false;
            int count = 0;
            foreach (var sample in recent)
            {
                float distance = Vector2.Distance(position, sample.position);
                if (distance <= .2f)
                {
                    if (anchored && away) count++;
                    anchored = true;
                    away = false;
                }
                else if (anchored && distance > .4f) away = true;
            }
            return count;
        }
        public void Write(float[] output)
        {
            Array.Clear(output, 0, output.Length);
            if (samples.Count < 2) return;
            var current = samples[samples.Count - 1];
            var first = Window(10)[0];
            double path = current.path - first.path;
            output[0] = Mathf.Clamp01((float)((current.time - progressTime) / 30));
            output[1] = Mathf.Clamp01(Returns(Window(30)) / 3f);
            output[2] = Mathf.Clamp((float)((current.turn - first.turn) / (4 * Math.PI)), -1f, 1f);
            output[3] = path >= .05 ? Mathf.Clamp01((float)(Vector2.Distance(current.position, first.position) / path)) : 0f;
        }
        public bool LoopWindow
        {
            get
            {
                if (samples.Count < 2) return false;
                var current = samples[samples.Count - 1];
                var recent = Window(10);
                var first = recent[0];
                double path = current.path - first.path;
                return current.time - first.time >= 10 - 1e-5 && path >= 1
                    && Math.Abs(current.turn - first.turn) >= 2 * Math.PI - 1e-5
                    && Vector2.Distance(current.position, first.position) / path <= .25
                    && Returns(recent) > 0;
            }
        }
    }
}
