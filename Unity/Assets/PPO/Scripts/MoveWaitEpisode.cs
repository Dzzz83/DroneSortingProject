using UnityEngine;
using System.Collections.Generic;

namespace DroneSorting.PPO
{
    /// <summary>Simulation-time accounting for the shared Move/Wait candidate only.
    /// STOP/ack/restart is represented by an 80 ms stationary transition. Repeated
    /// actions do not restart it. No prediction or emergency evasion is modelled.</summary>
    public sealed class MoveWaitEpisode
    {
        public const float TransitionSeconds = .08f, TimeoutSeconds = 300f;
        public const float TimeCost = .01f;
        public string RewardSchedule { get; }
        private bool finished;

        public MoveWaitEpisode(string rewardSchedule = "baseline")
        {
            if (rewardSchedule != "baseline" && rewardSchedule != "stage2_reward_v1" && rewardSchedule != "loop_recovery_v2")
                throw new System.ArgumentException("Unknown Move/Wait reward schedule", nameof(rewardSchedule));
            RewardSchedule = rewardSchedule;
        }

        private bool Experimental => RewardSchedule != "baseline";
        public float Elapsed { get; private set; }
        public float WaitingSeconds { get; private set; }
        public int Rejections { get; private set; }
        public int Move { get; private set; }
        public float BestRemaining { get; private set; }
        private float transitionRemaining, routeAnchor;
        private readonly Queue<Vector2> routeHistory = new Queue<Vector2>();
        private Vector2 routeBefore;
        private bool loopWindow;
        public float TimeReward { get; private set; }
        public float ProgressReward { get; private set; }
        public float RejectionReward { get; private set; }
        public float LoopReward { get; private set; }
        public float TerminalReward { get; private set; }
        public void SetLoopWindow(bool eligible) => loopWindow = eligible;

        public void Reset(float remaining)
        {
            Elapsed = WaitingSeconds = transitionRemaining = 0f;
            Rejections = Move = 0;
            BestRemaining = routeAnchor = remaining;
            routeHistory.Clear();
            routeBefore = Vector2.zero;
            routeHistory.Enqueue(new Vector2(0, remaining));
            loopWindow = false;
            TimeReward = ProgressReward = RejectionReward = LoopReward = TerminalReward = 0f;
            finished = false;
        }

        public void Choose(int move)
        {
            if (move != 0 && move != 1) throw new System.ArgumentOutOfRangeException(nameof(move));
            if (Move != move) transitionRemaining = TransitionSeconds;
            Move = move;
        }

        public bool CanMove => Move == 1 && transitionRemaining <= 1e-6f;

        public float Advance(float seconds, float remaining, bool rejected, bool translated = false)
        {
            if (!float.IsFinite(seconds) || seconds <= 0f || !float.IsFinite(remaining))
                throw new System.ArgumentOutOfRangeException(nameof(seconds));
            if (finished) return 0f;
            bool moving = CanMove;
            Elapsed += seconds;
            if (!CanMove) WaitingSeconds += seconds;
            transitionRemaining = Mathf.Max(0f, transitionRemaining - seconds);
            if (rejected) Rejections++;
            // Reward only a new best static route distance. A loop cannot earn
            // the same progress twice; time costs apply even on terminal steps.
            float progress = Mathf.Max(0f, BestRemaining - remaining);
            BestRemaining = Mathf.Min(BestRemaining, remaining);
            float rejectionCost = rejected ? (Experimental ? .05f * seconds : .02f) : 0f;
            if (BestRemaining <= routeAnchor - .5f)
            {
                routeAnchor = BestRemaining;
                loopWindow = false;
            }
            routeHistory.Enqueue(new Vector2(Elapsed, BestRemaining));
            float cutoff = Elapsed - 10f;
            while (routeHistory.Count > 1 && routeHistory.Peek().x < cutoff)
                routeBefore = routeHistory.Dequeue();
            Vector2 after = routeHistory.Peek();
            float windowBest = routeBefore.x < cutoff && after.x > routeBefore.x
                ? Mathf.Lerp(routeBefore.y, after.y, (cutoff - routeBefore.x) / (after.x - routeBefore.x)) : after.y;
            float loop = RewardSchedule == "loop_recovery_v2" && loopWindow
                && Elapsed >= 10f && windowBest - BestRemaining < .5f && translated && moving && !rejected ? .02f * seconds : 0f;
            TimeReward -= TimeCost * seconds;
            ProgressReward += (Experimental ? .05f : .02f) * progress;
            RejectionReward -= rejectionCost;
            LoopReward -= loop;
            return (Experimental ? .05f : .02f) * progress - TimeCost * seconds - rejectionCost - loop;
        }

        public bool TimedOut => Elapsed >= TimeoutSeconds;
        public float Finish(AvoidanceOutcome outcome)
        {
            if (finished) return 0f;
            finished = true;
            TerminalReward = !Experimental ? (outcome == AvoidanceOutcome.Goal ? 1f : -1f)
                : outcome == AvoidanceOutcome.Goal ? 2f : outcome == AvoidanceOutcome.Contact ? -3f : -2f;
            return TerminalReward;
        }
    }
}
