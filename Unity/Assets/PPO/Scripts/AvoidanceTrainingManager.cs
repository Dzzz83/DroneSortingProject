using System.Collections.Generic;
using Unity.MLAgents;
using UnityEngine;

namespace DroneSorting.PPO
{
    /// <summary>
    /// Builds a grid of independent AvoidanceArenas at Play so many agents train in parallel.
    /// Place on one GameObject in the AvoidanceTraining scene.
    /// </summary>
    public class AvoidanceTrainingManager : MonoBehaviour
    {
        public int arenaCount = 36;
        public float arenaSize = 48f;
        public float arenaSpacing = 56f; // a multiple of the 0.25 m cell, like ROS's grid

        /// <summary>
        /// Evaluation seed sent from Python as the "eval_seed" environment parameter.
        /// 0 means training: layouts stay unseeded. Any other value makes arena i's k-th
        /// episode (counted from the last env.reset) use the same layout every run.
        /// </summary>
        public static int EvalSeed { get; private set; }

        public static int EvaluationStage { get; private set; }

        private readonly List<AvoidanceArena> arenas = new List<AvoidanceArena>();

        private void Awake()
        {
            // Keep simulating while the editor is unfocused; otherwise Unity throttles Play Mode
            // and mlagents-learn times out waiting for the environment.
            Application.runInBackground = true;

            string pilotMode = System.Environment.GetEnvironmentVariable("PPO_PILOT");
            bool policyPilot = pilotMode == "cnn" || pilotMode == "mlp";
            if (policyPilot)
            {
                string configuredArenas = System.Environment.GetEnvironmentVariable("PPO_ARENAS");
                arenaCount = 2;
                if (configuredArenas != null && (!int.TryParse(configuredArenas, out arenaCount) ||
                    (arenaCount != 1 && arenaCount != 2)))
                    throw new System.InvalidOperationException("PPO_ARENAS must be 1 or 2.");
                Random.InitState(17);
            }

            else
            {
                arenaSize = 64f;
                arenaSpacing = 72f;
            }
            // PPO_MISSION_ARENAS=n: the last n arenas fly the exported TwoWarehouseDelivery course.
            int missions = 0;
            string configured = System.Environment.GetEnvironmentVariable("PPO_MISSION_ARENAS");
            if (!policyPilot && configured != null && (!int.TryParse(configured, out missions) || missions < 0 || missions > arenaCount))
                throw new System.InvalidOperationException("PPO_MISSION_ARENAS must be 0 to the arena count.");
            // PPO_DRILL_ARENAS=n: the last n of those only practise meeting the second truck.
            int drills = 0;
            configured = System.Environment.GetEnvironmentVariable("PPO_DRILL_ARENAS");
            if (!policyPilot && configured != null && (!int.TryParse(configured, out drills) || drills < 0 || drills > missions))
                throw new System.InvalidOperationException("PPO_DRILL_ARENAS must be 0 to PPO_MISSION_ARENAS.");
            int columns = Mathf.CeilToInt(Mathf.Sqrt(arenaCount));
            for (int i = 0; i < arenaCount; i++)
            {
                var go = new GameObject("Arena" + i);
                go.transform.SetParent(transform, false);
                go.transform.localPosition = new Vector3((i % columns) * arenaSpacing, 0f, (i / columns) * arenaSpacing);
                var arena = go.AddComponent<AvoidanceArena>();
                arena.size = arenaSize;
                arena.index = i;
                if (i >= arenaCount - missions)
                {
                    arena.mission = true;
                    arena.drill = i >= arenaCount - drills;
                    arena.buildsMission = i == arenaCount - missions;
                    arena.size = MissionLayout.Size;
                    go.transform.localPosition = new Vector3(-128f, 0f, 64f); // one shared copy, clear of the grid
                }
                arena.Build(policyPilot);
                arenas.Add(arena);
            }

            // Raised on every Python env.reset(), before the agents restart their episodes.
            Academy.Instance.OnEnvironmentReset += OnEnvironmentReset;
        }

        private void OnDestroy()
        {
            if (Academy.IsInitialized)
            {
                Academy.Instance.OnEnvironmentReset -= OnEnvironmentReset;
            }
        }

        private void OnEnvironmentReset()
        {
            EvalSeed = Mathf.RoundToInt(Academy.Instance.EnvironmentParameters.GetWithDefault("eval_seed", 0f));
            EvaluationStage = Mathf.RoundToInt(Academy.Instance.EnvironmentParameters.GetWithDefault("curriculum_stage", 0f));
            if (EvaluationStage < 0 || EvaluationStage > CurriculumScenario.StageCount)
                throw new System.InvalidOperationException("curriculum_stage must be 0 through 6.");
            foreach (var arena in arenas)
            {
                arena.episodeIndex = 0;
            }
        }
    }
}
