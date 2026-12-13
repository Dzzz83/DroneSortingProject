using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.LowLevel;
using UnityEngine.Rendering;

/// <summary>
/// One pending acquisition per producer. Prepare mounts/renderer state before
/// queuing; acquire only after a normal game-camera context has finished. In the
/// pinned HDRP version GPU world data is updated before that context. Sensor-only
/// contexts cannot drain the queue, and nested render callbacks cannot recurse.
/// A player-loop generation also requires a normal scene-update opportunity after
/// preparation; another camera context in the same loop cannot release new work.
/// </summary>
public sealed class RenderedCaptureScheduler
{
    const double MaximumWaitSeconds = 2;
    static readonly List<RenderedCaptureScheduler> pending = new List<RenderedCaptureScheduler>();
    static bool draining;
    static ulong sceneUpdateGeneration;
    ulong queuedGeneration;
    sealed class SceneUpdateBoundary { }
    Action acquire;
    Func<bool> isCurrent;
    Action<Exception> failed;
    double queuedAt;

    public bool IsPending => acquire != null;
    public static bool IsAcquiring => draining;

    public bool Queue(Action acquisition, Func<bool> current, Action<Exception> failure)
    {
        if (IsPending) return false; // Coalesce periodic work, never build a backlog.
        if (acquisition == null || current == null || failure == null)
            throw new ArgumentNullException(nameof(acquisition));
        EnsureCallbacks();
        acquire = acquisition;
        isCurrent = current;
        failed = failure;
        queuedAt = Time.realtimeSinceStartupAsDouble;
        queuedGeneration = sceneUpdateGeneration;
        pending.Add(this);
        return true;
    }

    public void Cancel()
    {
        pending.Remove(this);
        acquire = null;
        isCurrent = null;
        failed = null;
    }

    static void EnsureCallbacks()
    {
        RenderPipelineManager.endContextRendering -= AfterContext;
        RenderPipelineManager.endContextRendering += AfterContext;
        var loop = PlayerLoop.GetCurrentPlayerLoop();
        bool changed = false;
        bool hasUpdate = false, hasRender = false;
        for (int i = 0; i < loop.subSystemList.Length; i++)
        {
            var system = loop.subSystemList[i];
            if (system.type == typeof(UnityEngine.PlayerLoop.Update))
            {
                hasUpdate = true;
                changed |= Insert(ref system, typeof(RenderedCaptureScheduler), CheckTimeouts, null);
            }
            if (system.type == typeof(UnityEngine.PlayerLoop.PostLateUpdate))
            {
                hasRender = true;
                changed |= Insert(ref system, typeof(SceneUpdateBoundary),
                    () => sceneUpdateGeneration++, typeof(UnityEngine.PlayerLoop.PostLateUpdate.FinishFrameRendering));
            }
            loop.subSystemList[i] = system;
        }
        if (!hasUpdate || !hasRender)
            throw new InvalidOperationException("The required Unity capture player-loop phases are unavailable.");
        if (changed) PlayerLoop.SetPlayerLoop(loop);
    }

    static bool Insert(ref PlayerLoopSystem parent, Type marker,
        PlayerLoopSystem.UpdateFunction callback, Type before)
    {
        var children = new List<PlayerLoopSystem>(parent.subSystemList);
        if (children.Exists(child => child.type == marker)) return false;
        int index = before == null ? children.Count : children.FindIndex(child => child.type == before);
        if (index < 0) throw new InvalidOperationException("The required render player-loop phase is unavailable.");
        children.Insert(index, new PlayerLoopSystem { type = marker, updateDelegate = callback });
        parent.subSystemList = children.ToArray();
        return true;
    }

    static void CheckTimeouts()
    {
        foreach (var request in pending.ToArray())
        {
            if (!request.IsPending) continue;
            try
            {
                if (!request.isCurrent()) { request.Cancel(); continue; }
            }
            catch (Exception error) { request.Fail(error); continue; }
            if (Time.realtimeSinceStartupAsDouble - request.queuedAt > MaximumWaitSeconds)
                request.Fail(new TimeoutException("No normal camera render opportunity within two seconds."));
        }
    }

    void Fail(Exception error)
    {
        var report = failed;
        Cancel();
        report?.Invoke(error);
    }

    static void AfterContext(ScriptableRenderContext context, List<Camera> cameras)
    {
        if (draining || pending.Count == 0 || !Application.isPlaying) return;
        bool normalCamera = false;
        foreach (var camera in cameras)
            if (camera != null && camera.enabled && camera.cameraType == CameraType.Game)
                normalCamera = true;
        if (!normalCamera) return;

        draining = true;
        try
        {
            // Snapshot preserves source order; newly queued work waits for the next context.
            foreach (var request in pending.ToArray())
            {
                if (!request.IsPending || request.queuedGeneration == sceneUpdateGeneration) continue;
                var acquisition = request.acquire;
                var current = request.isCurrent;
                var failure = request.failed;
                request.Cancel();
                try { if (current()) acquisition(); }
                catch (Exception error) { failure(error); }
            }
        }
        finally { draining = false; }
    }
}
