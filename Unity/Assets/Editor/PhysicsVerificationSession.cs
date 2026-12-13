using System;
using UnityEditor;
using UnityEngine;

/// <summary>Settings and cleanup for the two physics fixtures; scenarios own their reports and assertions.</summary>
public sealed class PhysicsVerificationSession
{
    readonly string key;
    readonly Action resetState;
    readonly Action cancelled;
    readonly Func<bool> continuing;

    public PhysicsVerificationSession(string key, Action resetState, Action cancelled, Func<bool> continuing = null)
    {
        this.key = key;
        this.resetState = resetState;
        this.cancelled = cancelled;
        this.continuing = continuing;
        EditorApplication.playModeStateChanged += OnPlayModeChanged;
    }

    public void Begin(bool physicsProfile)
    {
        if (SessionState.GetBool(key, false)) throw new InvalidOperationException("Verification is already running.");
        if (PhysicsFlightProfile.WarehouseHold)
            throw new InvalidOperationException("Deselect warehouse HOLD before starting a separate verification fixture.");
        resetState();
        SessionState.SetBool(key + ".PreviousProfile", SessionState.GetBool("Drone.PhysicsBench", false));
        SessionState.SetBool(key + ".PreviousWarehouse", SessionState.GetBool("Drone.PhysicsWarehouse", false));
        SessionState.SetBool("Drone.PhysicsWarehouse", false);
        SessionState.SetInt(key + ".PreviousFrameRate", Application.targetFrameRate);
        SessionState.SetInt(key + ".PreviousVSync", QualitySettings.vSyncCount);
        SessionState.SetBool(key + ".PreviousBackground", Application.runInBackground);
        SessionState.SetBool("Drone.PhysicsBench", physicsProfile);
        SessionState.SetBool(key, true);
    }

    void OnPlayModeChanged(PlayModeStateChange state)
    {
        if (state == PlayModeStateChange.EnteredEditMode && SessionState.GetBool(key, false)
            && !(continuing?.Invoke() ?? false)) cancelled();
    }

    public void Complete(int exit, Action<int> writeReport)
    {
        // Retire the flag before stopping Play so cancellation cannot report twice.
        SessionState.SetBool(key, false);
        try { resetState(); }
        catch (Exception error) { exit = 1; Debug.LogException(error); }
        try
        {
            SessionState.SetBool("Drone.PhysicsBench", SessionState.GetBool(key + ".PreviousProfile", false));
            SessionState.SetBool("Drone.PhysicsWarehouse", SessionState.GetBool(key + ".PreviousWarehouse", false));
            Application.targetFrameRate = SessionState.GetInt(key + ".PreviousFrameRate", -1);
            QualitySettings.vSyncCount = SessionState.GetInt(key + ".PreviousVSync", 0);
            Application.runInBackground = SessionState.GetBool(key + ".PreviousBackground", false);
        }
        catch (Exception error) { exit = 1; Debug.LogException(error); }
        try { writeReport(exit); }
        catch (Exception error) { exit = 1; Debug.LogException(error); }
        finally { EditorApplication.isPlaying = false; }
        if (Application.isBatchMode || Environment.GetEnvironmentVariable("PHYSICS_CHECKS_EXIT") == "1")
            EditorApplication.Exit(exit);
    }
}
