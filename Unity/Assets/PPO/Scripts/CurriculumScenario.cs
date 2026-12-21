using System;

namespace DroneSorting.PPO
{
    /// <summary>Six stages, with 20% earlier-stage rehearsal during training.
    /// Evaluation pins one stage; selection uses its own seeded RNG so layout
    /// random calls and independent arenas cannot change the rehearsal mix.</summary>
    public static class CurriculumScenario
    {
        public const int StageCount = 6;

        public static int Select(int stage, int seed, bool evaluation)
        {
            if (stage < 1 || stage > StageCount) throw new ArgumentOutOfRangeException(nameof(stage));
            var random = new Random(seed);
            return evaluation || stage == 1 || random.NextDouble() >= .2
                ? stage : random.Next(1, stage);
        }

        public static int ConfiguredStage
        {
            get
            {
                string value = Environment.GetEnvironmentVariable("PPO_CURRICULUM_STAGE");
                if (string.IsNullOrEmpty(value)) return 0;
                if (!int.TryParse(value, out int stage) || stage < 1 || stage > StageCount)
                    throw new InvalidOperationException("PPO_CURRICULUM_STAGE must be 1 through 6.");
                return stage;
            }
        }
    }
}
