"""Build an isolated, trace-enabled copy of the v2 runner. Never launch training."""
import argparse
from pathlib import Path
import shutil

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def replace_once(path, anchor, replacement):
    source = path.read_text()
    if source.count(anchor) != 1:
        raise RuntimeError(f'Expected one trace insertion point in {path}: {anchor}')
    path.write_text(source.replace(anchor, replacement))


def instrument(project, training):
    launcher = training / 'headless.py'
    replace_once(launcher, "str(Path(sys.executable).with_name('mlagents-learn'))",
                 "sys.executable, str(Path(__file__).with_name('trace_ppo.py'))")
    replace_once(launcher, "    env['PPO_CONTRACT'] = args.contract",
                 """    env.pop('PPO_DECISION_TRACE', None)
    if args.mode in ('train', 'curriculum-eval'):
        if args.arenas != 1 or args.contract != 'shared_move_wait_v2':
            parser.error('Training trace requires one v2 arena')
        env['PPO_DECISION_TRACE'] = str(output / 'decisions.csv')
    env['PPO_CONTRACT'] = args.contract""")
    replace_once(launcher, "    env['PPO_REWARD_SCHEDULE'] = args.reward_schedule",
                 "    env['CUDA_VISIBLE_DEVICES'] = ''\n    env['PPO_REWARD_SCHEDULE'] = args.reward_schedule")
    replace_once(launcher,
        "                gpu = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,used_memory',\n                                      '--format=csv,noheader,nounits'], capture_output=True, text=True)",
        "                gpu = subprocess.CompletedProcess([], 0, stdout='')  # CPU profile; no NVIDIA tools required")
    scripts = project / 'Assets/PPO/Scripts'
    shutil.copy2(HERE / 'DecisionTrace.cs', scripts)
    agent = scripts / 'DronePolicyPilotAgent.cs'
    replace_once(agent, '        private bool hasDecided;', '''        private bool hasDecided;
        private DecisionTrace trace;

        protected override void OnDisable()
        {
            base.OnDisable();
            trace?.Dispose();
        }''')
    replace_once(agent, '            course.BeginEpisode(out Vector3 start, out Vector3 goal);',
                 '''            course.BeginEpisode(out Vector3 start, out Vector3 goal);
            if (trace == null)
            {
                string path = System.Environment.GetEnvironmentVariable("PPO_DECISION_TRACE");
                if (!string.IsNullOrEmpty(path)) trace = new DecisionTrace(path);
            }''')
    replace_once(agent, '            hasDecided = true;', '''            // EndEpisode also requests an observation after the terminal row.
            if (hasDecided && !freshDecision && episode.TerminalReward == 0f)
                trace?.Record(dynamicArena, episode, transform.position, remaining, lastTurn);
            hasDecided = true;''')
    replace_once(agent, '            memory.Clear();', '            trace?.Begin(start, goal, speed);\n            memory.Clear();')
    finish = '            AddReward(episode.Finish(outcome));'
    replace_once(agent, finish, finish + '''
            trace?.Record(dynamicArena, episode, transform.position, remaining, lastTurn, outcome.ToString());''')


def stage(destination):
    if not destination.is_relative_to(ROOT / 'ROS1/build'):
        raise ValueError('Choose a fresh directory under ROS1/build')
    destination.mkdir(parents=True, exist_ok=False)
    training = destination / 'Training/ppo_avoidance'
    training.mkdir(parents=True)
    for source in [*HERE.parent.glob('*.py'), HERE.parent / 'ppo_curriculum.yaml', HERE / 'trace_ppo.py', HERE / 'control.py', HERE / 'transfer.py']:
        shutil.copy2(source, training)
    project = destination / 'project'
    for folder in ('Assets', 'Packages', 'ProjectSettings'):
        shutil.copytree(ROOT / 'Unity' / folder, project / folder)
    instrument(project, training)
    # Fail before entering Play when a copied/stale import cache has lost the
    # scene's manager reference. Do not silently create a replacement scene.
    replace_once(project / 'Assets/PPO/Editor/HeadlessTraining.cs',
                 '            EditorApplication.isPlaying = true;',
                 '''            var manager = UnityEngine.GameObject.Find("TrainingManager");
            if (manager == null || manager.GetComponent<AvoidanceTrainingManager>() == null)
            {
                UnityEngine.Debug.LogError("Training scene manager reference missing; reimport in a fresh staged project without copied Library/Temp caches.");
                EditorApplication.Exit(2);
                return;
            }
            EditorApplication.isPlaying = true;''')
    config = training / 'ppo_curriculum.yaml'
    replace_once(config, 'device: cuda', 'device: cpu')
    staged_runner = training / 'run_curriculum.py'
    replace_once(staged_runner, 'if recovery and index == 0:',
                 "if recovery and index == 0 and state['stage'] == 1:")
    replace_once(launcher := training / 'headless.py', "    parser.add_argument('--training-seed', type=int, default=17)",
                 "    parser.add_argument('--layout-seed', type=int)\n    parser.add_argument('--training-seed', type=int, default=17)")
    replace_once(launcher, "env['PPO_TRAINING_SEED'] = str(args.training_seed)",
                 "env['PPO_TRAINING_SEED'] = str(args.layout_seed if args.layout_seed is not None else args.training_seed)")
    replace_once(launcher, 'training_seed=args.training_seed, arenas=', 'layout_seed=args.layout_seed, training_seed=args.training_seed, arenas=')
    replace_once(launcher, "    parser.add_argument('--layout-seed', type=int)",
                 "    parser.add_argument('--critic-fix', action='store_true')\n    parser.add_argument('--layout-seed', type=int)")
    replace_once(launcher, "    env['PPO_CONTRACT'] = args.contract",
                 "    env['PPO_CRITIC_FIX'] = '1' if args.critic_fix else '0'\n    env['PPO_CONTRACT'] = args.contract")
    replace_once(staged_runner, "'--stage', str(stage_number), '--training-seed', str(seed), '--config', str(config_path),",
                 "'--stage', str(stage_number), '--training-seed', str(seed), '--layout-seed', str(manifest.get('layout_seeds', seeds)[index - offset]), *(['--critic-fix'] if manifest.get('treatment') == 'critic_old_value_key' else []), '--config', str(config_path),")
    # Preserve the runner's separate reference for preflight comparisons.
    for folder in ('Assets/PPO', 'Assets/Scripts/Sensors'):
        for source in (project / folder).rglob('*.cs'):
            target = destination / 'Unity' / source.relative_to(project)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, target)
    package = destination / 'ROS1/package'
    package.mkdir(parents=True)
    (package / 'python').symlink_to(ROOT / 'ROS1/package/python', target_is_directory=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    args = parser.parse_args()
    stage(args.destination.resolve())
