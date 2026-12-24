using System;
using System.Collections.Generic;
using System.IO;
using DroneSorting.PPO;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Measured-history parity, reward controls and recorded-action replay. No learning.</summary>
public static class RecoveryVerification
{
    [Serializable] public class Input { public Episode[] episodes; }
    [Serializable] public class Episode
    {
        public int seed, episode;
        public float[] turns;
        public int expected_rejections;
        public bool expected_goal;
    }
    [Serializable] public class Row
    {
        public int seed, episode, rejections, decisions;
        public bool goal;
        public float loop_reward, total_reward, seconds;
        public List<float> samples = new List<float>(); // time,x,z,heading,goal distance,4 features,route distance
    }
    [Serializable] public class Result { public int assertions; public List<Row> episodes = new List<Row>(); public List<float> controls = new List<float>(); }
    static int assertions;
    static void Require(bool valid, string message)
    {
        assertions++;
        if (!valid) throw new InvalidOperationException(message);
    }
    static void VerifyNonLoops()
    {
        foreach (string path in new[] { "hold", "bend", "corridor", "reverse" })
        {
            var history = new RecoveryMemory();
            for (int i = 0; i <= 200; i++)
            {
                float t = i * .1f;
                float angle = path == "hold" ? t * 90 : path == "bend" ? Mathf.Min(t * 5, 90)
                    : path == "reverse" && t > 10 ? 180 : 0;
                Vector3 p = path == "hold" ? Vector3.zero : path == "reverse"
                    ? new Vector3(0, 0, t <= 10 ? t : 20 - t) : new Vector3(t, 0, t * .2f);
                history.Record(p, Quaternion.Euler(0, angle, 0) * Vector3.forward, t, 20);
                Require(!history.LoopWindow, path + " is not a sustained loop");
            }
        }
        float? mirroredCost = null;
        foreach (int sign in new[] { -1, 1 })
        {
            var history = new RecoveryMemory();
            var episode = new MoveWaitEpisode("loop_recovery_v2");
            episode.Reset(20);
            episode.Choose(1);
            for (int i = 0; i <= 300; i++)
            {
                float t = i * .1f, angle = sign * t * 72;
                Vector3 p = Quaternion.Euler(0, angle, 0) * Vector3.forward * .25f;
                history.Record(p, Quaternion.Euler(0, angle + 90, 0) * Vector3.forward, t, 20);
                episode.SetLoopWindow(history.LoopWindow);
                episode.Advance(.1f, 20, false, true);
            }
            Require(episode.LoopReward < -.3f, "tight loops detected");
            if (mirroredCost.HasValue) Require(Mathf.Abs(episode.LoopReward - mirroredCost.Value) < 1e-6f, "mirrored loop cost");
            mirroredCost = episode.LoopReward;
        }
    }
    public static void Run()
    {
        string output = Environment.GetEnvironmentVariable("RECOVERY_OUTPUT");
        if (string.IsNullOrEmpty(output)) throw new InvalidOperationException("RECOVERY_OUTPUT required");
        const float seconds = .0199999921f; // measured runtime timestep of the preserved evaluation
        var result = new Result();
        var history = new RecoveryMemory();
        var features = new float[4];
        // A mirrored closed circle, followed by a stationary turn, warm-up/reset
        // and duplicate time controls. Export every sample for Python parity.
        foreach (int sign in new[] { -1, 1 })
        {
            history.Clear();
            for (int i = 0; i <= 401; i++)
            {
                double time = i * .101;
                float angle = sign * (float)time * 2 * Mathf.PI / 5;
                Vector3 p = new Vector3(Mathf.Sin(angle), 2.8f, Mathf.Cos(angle));
                Vector3 h = new Vector3(Mathf.Sin(angle + Mathf.PI / 2), 0, Mathf.Cos(angle + Mathf.PI / 2));
                history.Record(p, h, time, 20);
                history.Write(features);
                result.controls.AddRange(new[] { (float)time, p.x, p.z, Mathf.Atan2(h.x, h.z), 20f });
                result.controls.AddRange(features);
                if (i == 0) Require(Array.TrueForAll(features, v => v == 0), "zero initialization");
            }
            Require(history.LoopWindow, "circle detected in either direction");
            var before = (float[])features.Clone();
            history.Record(Vector3.zero, Vector3.forward, 401 * .101, 0);
            history.Write(features);
            Require(Array.TrueForAll(new[] { 0, 1, 2, 3 }, i => features[i] == before[i]), "duplicate time ignored");
        }
        VerifyNonLoops();
        foreach (bool translated in new[] { false, true })
        {
            var episode = new MoveWaitEpisode("loop_recovery_v2");
            episode.Reset(20);
            episode.Choose(1);
            episode.Advance(11, 20, false);
            episode.SetLoopWindow(true);
            episode.Advance(1, 20, false, translated);
            Require(Mathf.Abs(episode.LoopReward - (translated ? -.02f : 0)) < 1e-6f, "translation-only cost");
            float cost = episode.LoopReward;
            episode.Advance(1, 20, true, true);
            Require(episode.LoopReward == cost, "blocked tick free of loop cost");
            episode.Choose(0);
            episode.Advance(1, 20, false, true);
            Require(episode.LoopReward == cost, "wait free of loop cost");
            episode.Choose(1);
            episode.Advance(.02f, 20, false, true);
            Require(episode.LoopReward == cost, "transition free of loop cost");
            episode.Advance(1, 19, false, true);
            Require(episode.LoopReward == cost, "progress clears eligibility");
        }
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        string input = Environment.GetEnvironmentVariable("RECOVERY_INPUT");
        if (!string.IsNullOrEmpty(input))
        {
            var root = new GameObject("Recovery replay");
            root.SetActive(false);
            var arena = root.AddComponent<AvoidanceArena>();
            arena.Build(true);
            UnityEngine.Object.DestroyImmediate(root.transform.Find("DroneAgent").gameObject);
            root.SetActive(true);
            foreach (var selected in JsonUtility.FromJson<Input>(File.ReadAllText(input)).episodes)
            {
                // Arena episode seed formula is public; this reproduces evaluation
                // without opening an Academy/communicator in Edit mode.
                UnityEngine.Random.InitState(unchecked(selected.seed * 1000003 + selected.episode));
                arena.episodeIndex = selected.episode;
                // Pin the stage/seed via the same parameters used by runtime.
                typeof(AvoidanceTrainingManager).GetProperty("EvalSeed").SetValue(null, selected.seed);
                typeof(AvoidanceTrainingManager).GetProperty("EvaluationStage").SetValue(null, 2);
                arena.BeginEpisode(out Vector3 position, out Vector3 goal);
                Vector3 heading = (goal - position).normalized;
                history.Clear();
                var episode = new MoveWaitEpisode("loop_recovery_v2");
                episode.Reset(arena.RemainingDistance(position));
                episode.Choose(1);
                float speed = UnityEngine.Random.Range(.3f, 2f);
                var row = new Row { seed = selected.seed, episode = selected.episode };
                bool goalReached = false;
                for (int decision = 0; decision < selected.turns.Length; decision++)
                {
                    // Runtime fixed timestep is a float; accumulating double here
                    // preserves decision-time windows across long episodes.
                    double now = decision * 5 * (double)seconds;
                    history.Record(position, heading, now, Vector3.Distance(position, goal));
                    history.Write(features);
                    episode.SetLoopWindow(history.LoopWindow);
                    row.samples.AddRange(new[] { (float)now, position.x, position.z,
                        Mathf.Atan2(heading.x, heading.z), Vector3.Distance(position, goal) });
                    row.samples.AddRange(features);
                    row.samples.Add(arena.RemainingDistance(position));
                    row.samples.Add(history.LoopWindow ? 1f : 0f);
                    heading = Quaternion.Euler(0, selected.turns[decision] * 120f * .1f, 0) * heading;
                    for (int tick = 0; tick < 5; tick++)
                    {
                        Vector3 previous = position;
                        Vector3 next = position + heading * speed * seconds;
                        bool rejected = episode.CanMove && SafetyBox.Blocked(next);
                        if (episode.CanMove && !rejected) position = next;
                        episode.Advance(seconds, arena.RemainingDistance(position), rejected,
                            Vector3.Distance(position, previous) > 1e-6f);
                        goalReached = Vector3.Distance(position, goal) <= 1;
                        if (goalReached || episode.TimedOut) break;
                    }
                    row.decisions++;
                    if (goalReached || episode.TimedOut) break;
                }
                row.goal = goalReached;
                row.rejections = episode.Rejections;
                episode.Finish(goalReached ? AvoidanceOutcome.Goal : AvoidanceOutcome.Timeout);
                row.loop_reward = episode.LoopReward;
                row.total_reward = episode.TimeReward + episode.ProgressReward + episode.RejectionReward
                    + episode.LoopReward + episode.TerminalReward;
                row.seconds = episode.Elapsed;
                result.episodes.Add(row);
                File.WriteAllText(output + ".partial", JsonUtility.ToJson(result));
                Require(row.goal == selected.expected_goal && row.rejections == selected.expected_rejections,
                    "recorded replay mismatch " + selected.seed + "/" + selected.episode + " actual=" + row.rejections + " expected=" + selected.expected_rejections);
            }
            UnityEngine.Object.DestroyImmediate(root);
        }
        result.assertions = assertions;
        File.WriteAllText(output, JsonUtility.ToJson(result));
        Debug.Log("RECOVERY_VERIFIED assertions=" + assertions);
    }
}
