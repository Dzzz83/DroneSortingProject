using UnityEditor;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>Menu toggle for flying the PPO policy in TwoWarehouseDelivery on Play (no ROS).</summary>
    public static class PPODemoMenu
    {
        private const string MenuPath = "Tools/PPO/Fly PPO Policy On Play";

        [MenuItem(MenuPath)]
        private static void Toggle()
        {
            bool on = !EditorPrefs.GetBool(WarehouseAvoidanceDemo.PrefKey, false);
            EditorPrefs.SetBool(WarehouseAvoidanceDemo.PrefKey, on);
        }

        [MenuItem(MenuPath, true)]
        private static bool ToggleValidate()
        {
            Menu.SetChecked(MenuPath, EditorPrefs.GetBool(WarehouseAvoidanceDemo.PrefKey, false));
            return true;
        }

        [MenuItem("Tools/PPO/Enable PPO Demo")]
        private static void Enable() => EditorPrefs.SetBool(WarehouseAvoidanceDemo.PrefKey, true);

        private const string DirectPath = "Tools/PPO/Demo Direct To Delivery";

        [MenuItem(DirectPath)]
        private static void ToggleDirect() =>
            EditorPrefs.SetBool(WarehouseAvoidanceDemo.DirectPrefKey,
                !EditorPrefs.GetBool(WarehouseAvoidanceDemo.DirectPrefKey, false));

        [MenuItem(DirectPath, true)]
        private static bool ToggleDirectValidate()
        {
            Menu.SetChecked(DirectPath, EditorPrefs.GetBool(WarehouseAvoidanceDemo.DirectPrefKey, false));
            return true;
        }

        [MenuItem("Tools/PPO/Disable PPO Demo")]
        private static void Disable() => EditorPrefs.SetBool(WarehouseAvoidanceDemo.PrefKey, false);
    }
}
