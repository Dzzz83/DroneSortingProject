using UnityEditor;

namespace DroneSorting.PPO.EditorTools
{
    /// <summary>Menu toggle for flying the PPO policy in TwoWarehouseDelivery on Play (no ROS).
    /// Lasts until the editor closes: the demo switches ROS off, so it must not linger.</summary>
    public static class PPODemoMenu
    {
        private const string MenuPath = "Tools/PPO/Fly PPO Policy On Play";

        [MenuItem(MenuPath)]
        private static void Toggle()
        {
            bool on = !SessionState.GetBool(WarehouseAvoidanceDemo.PrefKey, false);
            SessionState.SetBool(WarehouseAvoidanceDemo.PrefKey, on);
        }

        [MenuItem(MenuPath, true)]
        private static bool ToggleValidate()
        {
            Menu.SetChecked(MenuPath, SessionState.GetBool(WarehouseAvoidanceDemo.PrefKey, false));
            return true;
        }

        [MenuItem("Tools/PPO/Enable PPO Demo")]
        private static void Enable() => SessionState.SetBool(WarehouseAvoidanceDemo.PrefKey, true);

        private const string DirectPath = "Tools/PPO/Demo Direct To Delivery";

        [MenuItem(DirectPath)]
        private static void ToggleDirect() =>
            SessionState.SetBool(WarehouseAvoidanceDemo.DirectPrefKey,
                !SessionState.GetBool(WarehouseAvoidanceDemo.DirectPrefKey, false));

        [MenuItem(DirectPath, true)]
        private static bool ToggleDirectValidate()
        {
            Menu.SetChecked(DirectPath, SessionState.GetBool(WarehouseAvoidanceDemo.DirectPrefKey, false));
            return true;
        }

        [MenuItem("Tools/PPO/Disable PPO Demo")]
        private static void Disable() => SessionState.SetBool(WarehouseAvoidanceDemo.PrefKey, false);
    }
}
