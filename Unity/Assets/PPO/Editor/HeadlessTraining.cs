using UnityEditor;
using UnityEditor.SceneManagement;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>
    /// Plays the training scene without the editor window, for mlagents-learn or evaluate.py.
    /// Training/ppo_avoidance/headless.sh starts both sides. RunDemo plays the warehouse demo
    /// instead and logs each leg.
    /// </summary>
    [InitializeOnLoad]
    public static class HeadlessTraining
    {
        private const string Pending = "DroneSorting.PPO.HeadlessPlay";
        private const double QuietSeconds = 10;
        private static double quietSince;

        // Packages can trigger one more recompile just after startup. A script reload during
        // Play breaks the trainer connection, so wait (across reloads) until compiling stops.
        static HeadlessTraining()
        {
            EditorApplication.update += StopWhenRequested;
            if (!SessionState.GetBool(Pending, false)) return;
            quietSince = EditorApplication.timeSinceStartup;
            EditorApplication.update += PlayWhenSettled;
        }

        private static void StopWhenRequested()
        {
            string stopFile = System.Environment.GetEnvironmentVariable("PPO_STOP_FILE");
            if (string.IsNullOrEmpty(stopFile) || !System.IO.File.Exists(stopFile)) return;
            EditorApplication.isPlaying = false;
            EditorApplication.Exit(0);
        }

        public static void Run() => Begin("Assets/PPO/AvoidanceTraining.unity");
        public static void RunDemo()
        {
            SessionState.SetBool(WarehouseAvoidanceDemo.PrefKey, true);
            SessionState.SetBool(WarehouseAvoidanceDemo.DirectPrefKey, true);
            Begin("Assets/Scenes/TwoWarehouseDelivery.unity");
        }

        private static void Begin(string scene)
        {
            SessionState.SetString(Pending + ".Scene", scene);
            SessionState.SetBool(Pending, true);
            quietSince = EditorApplication.timeSinceStartup;
            EditorApplication.update -= PlayWhenSettled;
            EditorApplication.update += PlayWhenSettled;
        }

        private static void PlayWhenSettled()
        {
            if (EditorApplication.isCompiling || EditorApplication.isUpdating)
                quietSince = EditorApplication.timeSinceStartup;
            if (EditorApplication.timeSinceStartup - quietSince < QuietSeconds) return;
            EditorApplication.update -= PlayWhenSettled;
            SessionState.SetBool(Pending, false);
            EditorSceneManager.OpenScene(SessionState.GetString(Pending + ".Scene", ""));
            EditorApplication.isPlaying = true;
        }
    }
}
