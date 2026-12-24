"""Script a candidate's actions through the real worker/controller in a loaded scene.

Run with the normal endpoint and MoveWaitWarehouseVerification recorder. This
verification fixture substitutes actions only: all sensing, STOP, approval,
feedback, execution and physical package/contact observations remain real.
It makes no learned-policy quality or autonomous pickup claim.
"""
import argparse
import json
from pathlib import Path
import time
from unittest.mock import patch

import numpy as np
import rospy
from std_msgs.msg import String

from drone_sorting.control.motion_controller import MotionController
from drone_sorting.interfaces import ros_topics


class ScriptedPolicy:
    cnn, side = True, 48

    def __init__(self):
        self.node = None
        self.start = None
        self.actions = []

    def __call__(self, observations):
        now = self.node.execution.status['simulation_time']
        if self.start is None:
            self.start = now
        elapsed = now - self.start
        move = int(elapsed < 1. or 36. <= elapsed < 37. or elapsed >= 39.)
        self.actions.append(dict(simulation_time=now, elapsed=elapsed, move=move))
        return np.zeros((1, 1), np.float32), np.array([[move]], np.int32)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rospy.init_node('move_wait_verification')
    rospy.set_param('~algorithm', 'ppo')
    rospy.set_param('~ppo_contract', 'shared_move_wait_v1')
    rospy.set_param('~ppo', dict(model='scripted-verification', decision_s=.1, segment_m=.25,
                               goal_radius_m=1., stall_s=30.))
    rospy.set_param('~destination', [34., 53., 2.8])
    rospy.set_param('~speed', .6)
    policy = ScriptedPolicy()
    records = []
    def record(message, topic):
        records.append(dict(topic=topic, wall_time=time.time(), data=json.loads(message.data)))
    rospy.Subscriber(ros_topics.TRAJECTORY_STATUS, String, record, callback_args='feedback', queue_size=100)
    rospy.Subscriber(ros_topics.APPROVED_TRAJECTORY, String, record, callback_args='command', queue_size=100)
    node = None
    result = {}
    try:
        with patch('drone_sorting.mapping.ppo_move_wait.PilotPolicy', return_value=policy):
            node = MotionController()
            policy.node = node
            deadline = time.monotonic() + 150
            last_status = None
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                reason = node.update()
                if reason != last_status:
                    rospy.loginfo('Move/Wait verification: %s', reason)
                    last_status = reason
                records.append(dict(topic='controller', wall_time=time.time(), reason=reason,
                                    command=node.command, terminal=node.terminal,
                                    decisions=node.planner.decisions if node.planner else 0))
                if node.terminal:
                    break
                node.wake.wait(.02)
                node.wake.clear()
            result = dict(terminal=node.terminal, decisions=len(policy.actions), actions=policy.actions,
                          records=records)
            if node.terminal != 'ARRIVED':
                raise RuntimeError('Move/Wait fixture failed: ' + str(node.terminal))
    finally:
        if node:
            node.close()
        args.output.write_text(json.dumps(result, indent=2) + '\n')
        args.output.with_suffix('.done').touch()


if __name__ == '__main__':
    main()
