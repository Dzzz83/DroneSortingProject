using System;
using System.IO;
using DroneSorting.PPO;
using UnityEditor.SceneManagement;
using UnityEngine;

/// <summary>Controls for stage rehearsal, pinned evaluation and seeded arena setup.</summary>
public static class CurriculumVerification
{
    static int assertions;
    public static void Run()
    {
        string output = Environment.GetEnvironmentVariable("CURRICULUM_OUTPUT");
        if (string.IsNullOrEmpty(output)) throw new InvalidOperationException("CURRICULUM_OUTPUT required");
        EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        for (int stage = 1; stage <= 6; stage++)
        {
            var seen = new bool[stage + 1];
            int rehearsals = 0;
            for (int seed = 1; seed <= 1000; seed++)
            {
                int selected = CurriculumScenario.Select(stage, seed, false);
                Require(selected >= 1 && selected <= stage, "no future stage");
                Require(selected == CurriculumScenario.Select(stage, seed, false), "repeatable selection");
                Require(CurriculumScenario.Select(stage, seed, true) == stage, "evaluation pins stage");
                seen[selected] = true;
                if (selected < stage) rehearsals++;
            }
            for (int previous = 1; previous <= stage; previous++) Require(seen[previous], "retained stage " + previous);
            Require(stage == 1 ? rehearsals == 0 : rehearsals >= 170 && rehearsals <= 230, "20 percent rehearsal");
            Environment.SetEnvironmentVariable("PPO_CURRICULUM_STAGE", stage.ToString());
            var root = new GameObject("Stage" + stage);
            root.SetActive(false);
            var arena = root.AddComponent<AvoidanceArena>();
            arena.Build(true);
            var behavior = root.transform.Find("DroneAgent").GetComponent<Unity.MLAgents.Policies.BehaviorParameters>();
            Require(behavior.BrainParameters.VectorObservationSize == DronePolicyPilotAgent.ConfiguredVectorSize,
                "selected vector contract");
            UnityEngine.Object.DestroyImmediate(root.transform.Find("DroneAgent").gameObject);
            root.SetActive(true);
            for (int episode = 0; episode < 20; episode++)
            {
                arena.episodeIndex = episode;
                arena.BeginEpisode(out Vector3 start, out Vector3 goal);
                string first = Snapshot(arena, start, goal);
                int selected = arena.EpisodeStage;
                Require(float.IsFinite(arena.RemainingDistance(start)), "reachable layout");
                Require(selected >= 1 && selected <= stage, "arena rehearsal bound");
                Require(selected != 1 || arena.LayoutKind == "open", "open stage has no clutter");
                Require(selected >= 4 || arena.Traffic.Movers.Count == 0, "static stage has no movers");
                Require(selected != 4 || arena.Traffic.Movers.Count == 1, "one mover stage");
                Require(selected != 5 || arena.Traffic.Movers.Count == 3, "multiple mover stage");
                arena.episodeIndex = episode;
                arena.BeginEpisode(out Vector3 replayStart, out Vector3 replayGoal);
                Require(first == Snapshot(arena, replayStart, replayGoal), "arena replay");
            }
            UnityEngine.Object.DestroyImmediate(root);
        }
        Environment.SetEnvironmentVariable("PPO_CURRICULUM_STAGE", null);
        File.WriteAllText(output, "{\"assertions\":" + assertions + ",\"passed\":true}");
        Debug.Log("CURRICULUM_VERIFIED assertions=" + assertions);
    }
    static string Snapshot(AvoidanceArena arena, Vector3 start, Vector3 goal)
    {
        string value = arena.EpisodeSeed + ":" + arena.EpisodeStage + ":" + arena.LayoutKind + start.ToString("R") + goal.ToString("R");
        foreach (Transform child in arena.transform)
            if (child.name.StartsWith("Obstacle") || child.GetComponent<PilotObstacleMotion>())
                value += child.name + child.gameObject.activeSelf + child.position.ToString("R") + child.localScale.ToString("R");
        return value;
    }
    static void Require(bool valid, string name)
    {
        assertions++;
        if (!valid) throw new InvalidOperationException("Curriculum control failed: " + name);
    }
}
