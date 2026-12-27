"""The student that copies teacher.py, for recording and flying offline.

The planner and its inputs are the ones ROS flies, drone_sorting.mapping.ppo_history, so training sees exactly what a
live flight does. This adds only a place for train_student.py's recorder to watch each step and overrule it.
"""
from drone_sorting.control import planning_worker
from drone_sorting.mapping.ppo_history import (  # noqa: F401
    ACTIONS, CONTEXT, HOLD, VECTOR, HistoryPlanner, Policy, unpack)


class StudentPlanner(HistoryPlanner):
    recorder = None  # set by train_student.py while it records

    @staticmethod
    def load_policy(path, inspect_distribution=False):
        return None if path == "student" else Policy(path)  # without a model the recorder decides

    def choose(self, view, start, physical, destination, now):
        action = None if self.policy is None else super().choose(view, start, physical, destination, now)
        if self.recorder is not None:
            action = self.recorder.step(self, view, action, start, physical, destination, now)
        return action


def install():
    """Let the controller's next flight in this process be flown by the student."""
    planning_worker.HistoryPlanner = StudentPlanner


def uninstall():
    planning_worker.HistoryPlanner = HistoryPlanner
