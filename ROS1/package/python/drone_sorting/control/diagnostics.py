"""Optional 2 Hz display samples. No evidence or commands flow back from viewers."""
import json
import math
from typing import Any, Dict

import rospy
from std_msgs.msg import String

from drone_sorting.interfaces.ros_topics import NAVIGATION_DIAGNOSTICS
from drone_sorting.mapping.heuristic_planner import HeuristicPlanner
from drone_sorting.mapping.ppo_planner import PpoPlanner


def section(grid, center):
    """Bound the XY slice at vehicle height to 96 cells per axis, X first."""
    x, y, z = (v - low for v, low in zip(center, grid.lower))
    if not 0 <= z < grid.states.shape[2]:
        return None
    left, bottom = max(0, x - 48), max(0, y - 48)
    cells = grid.states[left:x+48, bottom:y+48, z]
    return dict(origin=[left + grid.lower[0], bottom + grid.lower[1], center[2]],
                cells=[''.join(map(str, column)) for column in cells.tolist()])


def inspection(controller, stamp, reason):
    grid = controller.map
    feedback = controller.execution.status
    if (not grid.fresh(stamp) or not feedback or feedback.get('session') != grid.session
            or feedback['reset_sequence'] != grid.reset_sequence):
        return None
    position = [feedback['position'][axis] for axis in 'xyz']
    center = grid.cell_at(position)
    planner = controller.planner
    detail: Dict[str, Any] = dict(session=grid.session, reset_sequence=grid.reset_sequence, stamp=stamp,
                  algorithm=controller.algorithm, reason=reason, position=position,
                  occupancy_stamp=grid.stamp, feedback_stamp=feedback['stamp_ms'] / 1000.,
                  current=section(grid.current, center), resolution=grid.settings.resolution,
                  boxes=grid.boxes, loaded=grid.loaded, proposed=controller.route[:128],
                  approved_tip=controller.command, queued=feedback.get('queued_segments'),
                  stop_reason=feedback.get('stop_reason'), stopped=feedback['stopped'],
                  starvation_count=feedback.get('starvation_count'), call=controller.planning_calls,
                  planning_s=controller.planning_seconds, sweep_total_s=controller.sweep_seconds)
    if isinstance(planner, HeuristicPlanner):
        dx, dy = (controller.goal[i] - position[i] for i in range(2))
        detail['heuristic'] = dict(bearing_deg=math.degrees(math.atan2(dy, dx)),
                                   side='right' if planner.side > 0 else 'left',
                                   bypass=planner.bypass, opening_start=planner.open_start,
                                   opening_m=planner.opening, recoveries=planner.recoveries,
                                   decision=planner.last_probe)
    elif isinstance(planner, PpoPlanner):
        if planner.last_inputs is not None:
            detail['ppo'] = dict(clearance_m=planner.last_inputs[0].tolist(),
                                 trail=planner.last_inputs[1].tolist(), action=float(planner.last_turn),
                                 heading_rad=planner.heading, decision=planner.decisions)
    elif controller.planner_stats:
        detail['memory'] = section(grid.memory(), center)
        stats = controller.planner_stats
        path = stats['raw_path']
        detail['search'] = dict(stats, route_cost_m=sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                                if path else None)
    return detail


class Diagnostics:
    def __init__(self):
        self.publisher = rospy.Publisher(NAVIGATION_DIAGNOSTICS, String, queue_size=1)
        self.next_sample = 0.

    def publish(self, controller, stamp, reason):
        if stamp < self.next_sample:
            return
        self.next_sample = stamp + .5
        try:
            if self.publisher.get_num_connections():
                data = inspection(controller, stamp, reason)
                if data:
                    payload = json.dumps(data, allow_nan=False)
                    if len(payload) <= 32768:
                        self.publisher.publish(String(payload))
        except Exception as error:
            # A display failure must never interrupt command supply.
            rospy.logwarn_throttle(5, 'Skipped navigation diagnostics: %s', error)
