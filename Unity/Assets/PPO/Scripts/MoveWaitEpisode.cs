using UnityEngine;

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
            if (rewardSchedule != "baseline" && rewardSchedule != "stage2_reward_v1")
                throw new System.ArgumentException("Unknown Move/Wait reward schedule", nameof(rewardSchedule));
            RewardSchedule = rewardSchedule;
        }

        private bool Experimental => RewardSchedule == "stage2_reward_v1";
        public float Elapsed { get; private set; }
        public float WaitingSeconds { get; private set; }
        public int Rejections { get; private set; }
        public int Move { get; private set; }
        public float BestRemaining { get; private set; }
        private float transitionRemaining;

        public void Reset(float remaining)
        {
            Elapsed = WaitingSeconds = transitionRemaining = 0f;
            Rejections = Move = 0;
            BestRemaining = remaining;
            finished = false;
        }

        public void Choose(int move)
        {
            if (move != 0 && move != 1) throw new System.ArgumentOutOfRangeException(nameof(move));
            if (Move != move) transitionRemaining = TransitionSeconds;
            Move = move;
        }

        public bool CanMove => Move == 1 && transitionRemaining <= 1e-6f;

        public float Advance(float seconds, float remaining, bool rejected)
        {
            if (!float.IsFinite(seconds) || seconds <= 0f || !float.IsFinite(remaining))
                throw new System.ArgumentOutOfRangeException(nameof(seconds));
            if (finished) return 0f;
            Elapsed += seconds;
            if (!CanMove) WaitingSeconds += seconds;
            transitionRemaining = Mathf.Max(0f, transitionRemaining - seconds);
            if (rejected) Rejections++;
            // Reward only a new best static route distance. A loop cannot earn
            // the same progress twice; time costs apply even on terminal steps.
            float progress = Mathf.Max(0f, BestRemaining - remaining);
            BestRemaining = Mathf.Min(BestRemaining, remaining);
            float rejectionCost = rejected ? (Experimental ? .05f * seconds : .02f) : 0f;
            return (Experimental ? .05f : .02f) * progress - TimeCost * seconds - rejectionCost;
        }

        public bool TimedOut => Elapsed >= TimeoutSeconds;
        public float Finish(AvoidanceOutcome outcome)
        {
            if (finished) return 0f;
            finished = true;
            if (!Experimental) return outcome == AvoidanceOutcome.Goal ? 1f : -1f;
            return outcome == AvoidanceOutcome.Goal ? 2f : outcome == AvoidanceOutcome.Contact ? -3f : -2f;
        }
    }
}
