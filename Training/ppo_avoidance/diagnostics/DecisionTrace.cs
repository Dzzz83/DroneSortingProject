using System;
using System.IO;
using UnityEngine;

namespace DroneSorting.PPO
{
    // One arena per launch. Flush each completed decision before the trainer
    // receives its reward. The final decision can have fewer than five ticks.
    internal sealed class DecisionTrace : IDisposable
    {
        private readonly StreamWriter output;
        private int decision, rejections;
        private float time, progress, rejection, loop;
        private Vector3 previous, start, goal;
        private float speed;
        public void Begin(Vector3 initial, Vector3 destination, float metresPerSecond)
        {
            previous = start = initial;
            goal = destination;
            speed = metresPerSecond;
        }

        public DecisionTrace(string path)
        {
            output = new StreamWriter(new FileStream(path, FileMode.CreateNew, FileAccess.Write, FileShare.Read));
            output.AutoFlush = true;
            output.WriteLine("seed,stage,layout,arena,episode,decision,turn,move,start_x,start_z,goal_x,goal_z,speed,x,z,route,displacement,elapsed,rejected,time,progress,rejection,loop,terminal,outcome");
        }

        public void Record(AvoidanceArena arena, MoveWaitEpisode episode, Vector3 position,
            float remaining, float turn, string outcome = "")
        {
            output.WriteLine(string.Concat(
                FormattableString.Invariant($"{arena.EpisodeSeed},{arena.EpisodeStage},{arena.LayoutKind},{arena.index},{arena.episodeIndex - 1},{decision},{turn:R},{episode.Move},"),
                FormattableString.Invariant($"{start.x:R},{start.z:R},{goal.x:R},{goal.z:R},{speed:R},"),
                FormattableString.Invariant($"{position.x:R},{position.z:R},{remaining:R},{Vector3.Distance(previous, position):R},{episode.Elapsed:R},{episode.Rejections - rejections},"),
                FormattableString.Invariant($"{episode.TimeReward - time:R},{episode.ProgressReward - progress:R},"),
                FormattableString.Invariant($"{episode.RejectionReward - rejection:R},{episode.LoopReward - loop:R},{episode.TerminalReward:R},{outcome}")));
            previous = position;
            decision++;
            time = episode.TimeReward;
            progress = episode.ProgressReward;
            rejection = episode.RejectionReward;
            loop = episode.LoopReward;
            rejections = episode.Rejections;
            if (outcome.Length == 0) return;
            decision = rejections = 0;
            time = progress = rejection = loop = 0;
        }

        public void Dispose() => output.Dispose();
    }
}
