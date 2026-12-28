"""Check that Unity's TrailMemory matches the ROS planner's on the same flights.

Flies fixed turns in the training arenas, rebuilds each path from the observations alone and
feeds it to ppo_planner.TrailMemory. Run with: headless.sh check
"""
import math
import sys
from pathlib import Path

import numpy as np
from mlagents_envs.base_env import ActionTuple
from mlagents_envs.environment import UnityEnvironment
from mlagents_envs.side_channel.engine_configuration_channel import EngineConfigurationChannel
from mlagents_envs.side_channel.environment_parameters_channel import EnvironmentParametersChannel
from mlagents_envs.side_channel.stats_side_channel import StatsSideChannel

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ROS1/package/python"))
from drone_sorting.mapping.ppo_planner import TrailMemory  # noqa: E402
from drone_sorting.mapping.ppo_traffic import INPUTS, SIZE, SPEEDS  # noqa: E402

params, engine = EnvironmentParametersChannel(), EngineConfigurationChannel()
params.set_float_parameter("eval_seed", 5.)
engine.set_configuration_parameters(time_scale=20.)
env = UnityEnvironment(file_name=None, base_port=5004, side_channels=[params, engine, StatsSideChannel()], timeout_wait=600)
trail_errors, goal_errors, seen = [], [], 0
try:
    env.reset()
    name = list(env.behavior_specs)[0]
    flights = {}
    for step in range(500):
        decisions, ended = env.get_steps(name)
        for agent in ended.agent_id:
            flights[agent] = None
        actions = np.zeros((len(decisions), 1), np.float32)
        for row, agent in enumerate(decisions.agent_id):
            obs = decisions.obs[0][row]
            if len(obs) != INPUTS:
                raise ValueError("Expected traffic_v1 observations")
            # Unity writes traffic sensors, five navigation features, then trail memory.
            navigation = obs[SIZE:SIZE + 5]
            trail = obs[SIZE + 5:]
            if step == 0:
                flights[agent] = dict(p=np.zeros(2), h=.7, memory=TrailMemory())
            f = flights.get(agent)
            # Straight runs with turns: crosses its own trail, differently in every arena.
            actions[row] = .35 * math.sin(step / 17. + row) + (.1 if row % 2 else -.1)
            if f is None:
                continue
            if obs[0] < .07:  # about to be held by the safety box: the path is no longer known
                flights[agent] = None
                continue
            distance = float(navigation[2]) * 20.
            f["memory"].record(tuple(f["p"]), distance)
            mine = f["memory"].features(tuple(f["p"]), f["h"], distance)
            trail_errors += list(np.abs(mine[:16] - trail[:16]))
            seen += int((trail[:16] > 0).sum())
            f["clamped"] = f.get("clamped", False) or navigation[2] >= .999
            if not f["clamped"]:
                goal_errors += list(np.abs(mine[16:] - trail[16:]))
            speed = SPEEDS[0] + (SPEEDS[1] - SPEEDS[0]) * float(navigation[3])
            for _ in range(5):  # physics steps per decision; clockwise turns are negative in ROS
                f["h"] -= float(actions[row, 0]) * math.radians(120.) * .02
                f["p"] = f["p"] + speed * .02 * np.array((math.cos(f["h"]), math.sin(f["h"])))
        env.set_actions(name, ActionTuple(continuous=actions))
        env.step()
finally:
    env.close()
t, g = np.array(trail_errors), np.array(goal_errors)
print(f"trail: {len(t)} values ({seen} visited), {np.mean(t < .02):.3%} match; "
      f"progress: {len(g)} values, {np.mean(g < .02):.3%} match")
