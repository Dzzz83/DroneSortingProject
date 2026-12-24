using System;
using System.Collections.Generic;
using System.IO;
using DroneSorting.PPO;
using UnityEditor.SceneManagement;
using UnityEngine;
using Random = UnityEngine.Random;

/// <summary>Seed replay, loaded contact and timed reward controls in an unsaved scene.</summary>
public static class DynamicScenarioVerification
{
    [Serializable] public class Replay { public int seed; public string kind; public string initial; public Vector3[] positions; }
    [Serializable] public class Results
    {
        public int assertions;
        public Replay[] replay;
        public float wait_short, detour_long, detour_short, wait_long, loop_reward;
    }
    static int assertions;

    public static void Run()
    {
        string output = Environment.GetEnvironmentVariable("DYNAMIC_SCENARIO_OUTPUT");
        if (string.IsNullOrEmpty(output)) throw new InvalidOperationException("DYNAMIC_SCENARIO_OUTPUT required");
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        var root = new GameObject("Replay arena");
        var traffic = new DynamicAvoidanceScenario(root.transform);
        var records = new List<Replay>();
        for (int seed = 12; seed < 18; seed++)
        {
            Replay first = ReplayTraffic(traffic, seed);
            Replay second = ReplayTraffic(traffic, seed);
            Require(JsonUtility.ToJson(first) == JsonUtility.ToJson(second), "traffic seed replay " + seed);
            records.Add(first);
        }
        traffic.Clear();
        var proxy = GameObject.CreatePrimitive(PrimitiveType.Cube).AddComponent<PilotObstacleMotion>();
        proxy.ResetPath(new[] { new Vector3(-4, 2.8f, 0), new Vector3(4, 2.8f, 0) }, Vector3.one, 100, 0);
        proxy.Advance(.081f);
        Vector3 drone = new Vector3(0, 2.8f, 0);
        Require(LoadedTrainingContact.MovingSweep(drone, drone, proxy), "stationary inter-decision contact");
        Require(LoadedTrainingContact.MovingSweep(drone + Vector3.back, drone + Vector3.forward, proxy), "moving inter-decision contact");
        Require(!LoadedTrainingContact.MovingSweep(drone + Vector3.forward * 8, drone + Vector3.forward * 8, proxy), "separated proxy");
        Require(proxy.VelocityAt(drone) == Vector3.zero, "arrival velocity zero");
        proxy.ResetPath(new[] { new Vector3(4, 2.8f, 0), new Vector3(4, 2.8f, 4) }, Vector3.one, 2, .04f);
        Require(proxy.VelocityAt(drone) == Vector3.zero && proxy.Previous == proxy.transform.position, "reset clears motion");
        proxy.Advance(.02f);
        Require(proxy.VelocityAt(drone) == Vector3.zero, "pause");
        proxy.Advance(.02f);
        proxy.Advance(.02f);
        Require(proxy.VelocityAt(drone) == Vector3.forward * 2, "turned velocity");
        UnityEngine.Object.DestroyImmediate(proxy.gameObject);
        var episode = new MoveWaitEpisode();
        episode.Reset(20);
        episode.Choose(1);
        for (int step = 0; step < 4; step++)
        {
            Require(!episode.CanMove, "transition delay " + step);
            episode.Choose(1);
            episode.Advance(.02f, 20, false);
        }
        Require(episode.CanMove, "restart after 80 ms");
        episode.Choose(0);
        for (int i = 0; i < 2000; i++) episode.Advance(.02f, 20, false);
        Require(!episode.CanMove && !episode.TimedOut && episode.WaitingSeconds > 39.9f, "long repeated wait");
        episode.Advance(.02f, 20, true);
        Require(episode.Rejections == 1, "unsafe rejection accounting");
        episode.Advance(261, 20, false);
        Require(episode.TimedOut, "bounded timeout");
        string schedule = Environment.GetEnvironmentVariable("PPO_REWARD_SCHEDULE") ?? "baseline";
        VerifyRewards("baseline");
        VerifyRewards("stage2_reward_v1");
        VerifyRewards("loop_recovery_v2");
        float fastWait = SafeReward(25, schedule), longDetour = SafeReward(40, schedule), shortDetour = SafeReward(20, schedule), slowWait = SafeReward(30, schedule);
        Require(fastWait > longDetour, "waiting beats long detour");
        Require(shortDetour > slowWait, "short detour beats waiting");
        episode.Reset(20);
        float loop = episode.Advance(1, 15, false) + episode.Advance(1, 20, false);
        float firstLoop = loop;
        loop += episode.Advance(1, 15, false) + episode.Advance(1, 20, false);
        Require(loop < firstLoop, "loop cannot farm repeated progress");
        Require(new MoveWaitEpisode(schedule).Finish(AvoidanceOutcome.Contact) < 0 &&
            new MoveWaitEpisode(schedule).Finish(AvoidanceOutcome.Timeout) < 0, "failure penalties");
        // Build real layout/route code without activating an Agent or communicator.
        root.SetActive(false);
        var arena = root.AddComponent<AvoidanceArena>();
        arena.Build(true);
        UnityEngine.Object.DestroyImmediate(root.transform.Find("DroneAgent").gameObject);
        root.SetActive(true);
        for (int seed = 101; seed < 107; seed++)
        {
            Random.InitState(seed);
            arena.BeginEpisode(out Vector3 start, out Vector3 goal);
            string initial = LayoutState(root.transform, start, goal);
            Require(float.IsFinite(arena.RemainingDistance(start)), "static navigable start " + seed);
            Random.InitState(seed);
            arena.BeginEpisode(out Vector3 replayStart, out Vector3 replayGoal);
            Require(initial == LayoutState(root.transform, replayStart, replayGoal), "static and traffic reset replay " + seed);
        }
        var result = new Results { assertions = assertions, replay = records.ToArray(), wait_short = fastWait,
            detour_long = longDetour, detour_short = shortDetour, wait_long = slowWait, loop_reward = loop };
        File.WriteAllText(output, JsonUtility.ToJson(result, true));
        Debug.Log("DYNAMIC_SCENARIOS_VERIFIED assertions=" + assertions);
    }
    static Replay ReplayTraffic(DynamicAvoidanceScenario traffic, int seed)
    {
        traffic.Reset(seed, new Vector3(0, 2.8f, -14), new Vector3(0, 2.8f, 14));
        string initial = "";
        foreach (var mover in traffic.Movers)
            initial += JsonUtility.ToJson(new Mover { path = mover.Path, size = mover.HalfSize * 2,
                speed = mover.Speed, pause = mover.PauseSeconds });
        var positions = new List<Vector3>();
        for (int step = 0; step < 300; step++)
        {
            traffic.Advance(.02f);
            foreach (var mover in traffic.Movers) positions.Add(mover.transform.position);
        }
        return new Replay { seed = seed, kind = traffic.Kind, initial = initial, positions = positions.ToArray() };
    }
    [Serializable] class Mover { public Vector3[] path; public Vector3 size; public float speed, pause; }
    static string LayoutState(Transform arena, Vector3 start, Vector3 goal)
    {
        string state = start.ToString("R") + goal.ToString("R");
        foreach (Transform child in arena)
            if (child.name.StartsWith("Obstacle") || child.GetComponent<PilotObstacleMotion>())
                state += child.name + child.gameObject.activeSelf + child.position.ToString("R") +
                    child.localScale.ToString("R") + child.rotation.ToString("R");
        return state;
    }
    static float SafeReward(float seconds, string schedule)
    {
        var episode = new MoveWaitEpisode(schedule);
        episode.Reset(20);
        return episode.Advance(seconds, 0, false) + episode.Finish(AvoidanceOutcome.Goal);
    }
    static void VerifyRewards(string schedule)
    {
        bool experimental = schedule != "baseline";
        var waiting = new MoveWaitEpisode(schedule);
        var moving = new MoveWaitEpisode(schedule);
        var blocked = new MoveWaitEpisode(schedule);
        waiting.Reset(20);
        moving.Reset(20);
        blocked.Reset(20);
        moving.Choose(1);
        float waitReward = 0f, moveReward = 0f, blockedReward = 0f;
        for (int tick = 0; tick < 50; tick++)
        {
            waitReward += waiting.Advance(.02f, 20, false);
            moveReward += moving.Advance(.02f, 20, false);
            blockedReward += blocked.Advance(.02f, 20, true);
        }
        Require(Mathf.Abs(waitReward + .01f) < 1e-5f, schedule + " one second time cost");
        Require(Mathf.Abs(waitReward - moveReward) < 1e-5f, schedule + " equal Move/Wait cost");
        Require(Mathf.Abs(blockedReward - waitReward + (experimental ? .05f : 1f)) < 1e-5f,
            schedule + " one second rejection cost");
        var episode = new MoveWaitEpisode(schedule);
        episode.Reset(20);
        Require(Mathf.Abs(episode.Advance(1, 15, false) - (experimental ? .24f : .09f)) < 1e-5f,
            schedule + " progress scale");
        episode.Advance(1, 20, false);
        Require(Mathf.Abs(episode.Advance(1, 15, false) + .01f) < 1e-5f, schedule + " no loop credit");
        foreach (AvoidanceOutcome outcome in new[] { AvoidanceOutcome.Goal, AvoidanceOutcome.Timeout, AvoidanceOutcome.Contact })
        {
            episode.Reset(20);
            float expected = !experimental ? (outcome == AvoidanceOutcome.Goal ? 1f : -1f)
                : outcome == AvoidanceOutcome.Goal ? 2f : outcome == AvoidanceOutcome.Contact ? -3f : -2f;
            Require(episode.Finish(outcome) == expected, schedule + " terminal " + outcome);
            Require(episode.Finish(outcome) == 0f && episode.Advance(.02f, 0, true) == 0f,
                schedule + " terminal applied once");
        }
        Require(SafeReward(25, schedule) > SafeReward(40, schedule), schedule + " wait versus long detour");
        Require(SafeReward(20, schedule) > SafeReward(30, schedule), schedule + " short detour versus wait");
    }
    static void Require(bool valid, string name)
    {
        assertions++;
        if (!valid) throw new InvalidOperationException("Dynamic scenario check failed: " + name);
    }
}
