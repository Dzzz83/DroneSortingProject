"""Fly the TwoWarehouseDelivery course offline with the real ROS motion controller.

Runs drone_sorting's MotionController unchanged against occupancy cells exported from the
Unity scene (CourseVoxelDump.Run) and a stand-in for Unity's trajectory executor that
enforces the same segment rules. ROS itself is replaced by a simulated clock and topics,
so transport delays, physics and the mission node are NOT covered.

  python Training/ppo_avoidance/fly_course.py ppo --model MODEL.onnx [--speed 0.4]
  python Training/ppo_avoidance/fly_course.py astar
  python Training/ppo_avoidance/fly_course.py ppo astar heuristic --trips 40   # same random trips for each
"""
import argparse
import base64
import json
import logging
import math
import sys
import time
import types
from concurrent.futures import ProcessPoolExecutor
from collections import Counter, deque
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ROS1" / "package" / "python"))
CLOCK = [1000.0]
PARAMS = {}
OUTBOX = deque()

# Loaded drone as Unity publishes it live (ROS axes, metres from the drone root, margin
# excluded): rotor regions, antenna and package, the parts that set the extents.
LOADED_BOXES = [[-1.33, -1.33, .2, 1.33, 1.33, .26], [.21, -.41, .168, .26, -.35, .522], [-.3, -.3, -1.25, .3, .3, -.65]]


class Publisher:
    def __init__(self, topic, *_args, **_kwargs):
        self.topic = topic

    def publish(self, message):
        OUTBOX.append((self.topic, message.data))


class Message:
    def __init__(self, data=None):
        self.data = data


def install_fake_ros():
    rospy = types.ModuleType("rospy")
    rospy.get_param = lambda name, default=None: PARAMS.get(name, default)
    rospy.get_time = lambda: CLOCK[0]
    rospy.Publisher = Publisher
    rospy.Subscriber = lambda *a, **k: None
    for name in ("loginfo", "logwarn", "logerr"):
        setattr(rospy, name, lambda *a, **k: None)
    std, msg = types.ModuleType("std_msgs"), types.ModuleType("std_msgs.msg")
    msg.String = msg.Bool = Message
    std.msg = msg
    sys.modules.update({"rospy": rospy, "std_msgs": std, "std_msgs.msg": msg})
    # Controller timeouts and planner timers follow simulated, not wall, time.
    time.monotonic = time.time = lambda: CLOCK[0]


class LeftCourse(RuntimeError):
    pass


class Course:
    def __init__(self, folder):
        meta = json.loads((folder / "cells.json").read_text())
        self.origin = np.array(meta["origin"])
        self.cells = np.fromfile(folder / "cells.bin", np.uint8).reshape(meta["shape"])

    def snapshot(self, position, sequence):
        low = np.floor(np.array(position) / .25).astype(int) - (16, 16, 12)
        a = low - self.origin
        window = self.cells[a[0]:a[0] + 32, a[1]:a[1] + 32, a[2]:a[2] + 24]
        if min(a) < 0 or window.shape != (32, 32, 24):
            raise LeftCourse(f"left the exported course at {position}")
        return json.dumps(dict(
            frame="warehouse", resolution=.25, shape=[32, 32, 24], origin=[int(v) for v in low],
            session="sim", reset_sequence=0, sequence=sequence, stamp=CLOCK[0], loaded=True,
            geometry=[dict(bounds=b) for b in LOADED_BOXES],
            states=base64.b64encode(window.tobytes()).decode()))


class Executor:
    """DroneCommandSubscriber's segment rules for constant-speed chains."""

    def __init__(self, position):
        self.position, self.queue = tuple(position), deque()
        self.sequence, self.stopped, self.explicit, self.chain = 0, True, False, None
        self.rejections = Counter()

    def stop(self, reason, explicit=False):
        if not explicit:
            self.rejections[reason] += 1
        self.queue.clear()
        self.stopped, self.explicit, self.chain = True, explicit, None

    def receive(self, data):
        p, previous = json.loads(data), self.sequence
        if p["sequence"] <= self.sequence:
            return
        self.sequence = p["sequence"]
        if p["stop"]:
            return self.stop("", explicit=True)
        start, end = (tuple(p[k][a] for a in "xyz") for k in ("start", "end"))
        if not 1e-6 <= math.dist(start, end) <= .25001 or p["expires_ms"] - p["issued_ms"] > 200:
            return self.stop("invalid_segment")
        moved = [i for i in range(3) if start[i] != end[i]]
        if p.get("steering"):
            chain = "steering" if 2 not in moved else None
        else:
            chain = (moved[0], end[moved[0]] > start[moved[0]]) if len(moved) == 1 else None
        if chain is None or (not self.explicit if p["restart"] else chain != self.chain):
            return self.stop("invalid_chain")
        anchor = self.position if p["restart"] else (self.queue[-1][0] if self.queue else self.position)
        if math.dist(anchor, start) > 2e-4 or (not p["restart"] and p["sequence"] != previous + 1):
            return self.stop("anchor_mismatch")
        if len(self.queue) >= 8 or self.remaining() + math.dist(start, end) > .255:
            return self.stop("queue_limit")
        self.stopped, self.explicit, self.chain = False, False, chain
        self.queue.append((end, p["speed"], p["expires_ms"]))

    def remaining(self):
        total, at = 0., self.position
        for end, _, _ in self.queue:
            total, at = total + math.dist(at, end), end
        return total

    def advance(self, dt):
        while self.queue and dt > 1e-12:
            end, speed, expiry = self.queue[0]
            if CLOCK[0] * 1000 >= expiry:
                return self.stop("segment_expired")
            gap = math.dist(self.position, end)
            used = min(dt, gap / speed)
            dt -= used
            if used * speed >= gap - 1e-12:
                self.position = end
                self.queue.popleft()
            else:
                f = used * speed / gap
                self.position = tuple(a + (b - a) * f for a, b in zip(self.position, end))

    def status(self):
        return json.dumps(dict(
            session="sim", reset_sequence=0, sequence=self.sequence, stopped=self.stopped,
            stamp_ms=int(CLOCK[0] * 1000), queued_segments=len(self.queue),
            remaining_distance=self.remaining(), position=dict(zip("xyz", self.position))))


def fly(course, start, goal, algorithm, speed, params, limit=600., verbose=False):
    from drone_sorting.control.motion_controller import MotionController
    from drone_sorting.interfaces import ros_topics
    PARAMS.clear()
    PARAMS.update({"~algorithm": algorithm, "~destination": list(goal), "~speed": speed,
                   "~motion_profile": "constant", "~loaded_navigation": True, **params})
    OUTBOX.clear()
    CLOCK[0] += 10.
    node, unit = MotionController(), Executor(start)
    began, path, reasons, tick, last = CLOCK[0], [tuple(start)], Counter(), 0, None
    while CLOCK[0] - began < limit:
        if tick % 10 == 0:  # 10 Hz occupancy
            try:
                node.receive_grid(Message(course.snapshot(unit.position, tick)))
            except LeftCourse:
                node.terminal = "left the exported map"
                break
            node.receive_course(Message(json.dumps(dict(
                reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id="sim"))))
        node.receive_feedback(Message(unit.status()))
        if tick % 4 == 0:  # 25 Hz controller
            reason = node.update(CLOCK[0])
            reasons[reason] += 1
            if verbose and reason != last and reason not in ("MOVING", "waiting_for_queue"):
                print(f"  {CLOCK[0] - began:6.1f}s {tuple(round(v, 2) for v in unit.position)} {reason}")
            last = reason
            while OUTBOX:
                topic, data = OUTBOX.popleft()
                if topic == ros_topics.APPROVED_TRAJECTORY:
                    unit.receive(data)
            if node.terminal:
                break
        CLOCK[0] += .01
        unit.advance(.01)
        if math.dist(path[-1], unit.position) > .1:
            path.append(unit.position)
        tick += 1
    return dict(arrived=node.terminal == "ARRIVED", terminal=node.terminal, seconds=CLOCK[0] - began,
                length=sum(math.dist(a, b) for a, b in zip(path, path[1:])), path=path,
                reasons=reasons, rejections=unit.rejections, end=unit.position,
                stops=reasons["fresh_stopping_sweep_blocked"])


def planner_params(algorithm, model):
    if algorithm != "ppo":
        return {}
    return {"~ppo": dict(model=model or str(ROOT / "ROS1/package/models/ppo_avoidance.onnx"),
                         decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}


def random_trips(course, count, seed):
    """Start in Warehouse A, goal in Warehouse B, both with the safety box free and 0.5 m spare."""
    rng, trips = np.random.default_rng(seed), []

    def free(x, y):
        low = np.floor(np.array((x - 2.08, y - 2.08, 1.3)) / .25).astype(int) - course.origin
        high = np.floor(np.array((x + 2.08, y + 2.08, 3.572)) / .25).astype(int) - course.origin + 1
        return not (course.cells[low[0]:high[0], low[1]:high[1], low[2]:high[2]] == 2).any()

    def point(y_low, y_high):
        while True:
            x, y = rng.uniform(26., 42.), rng.uniform(y_low, y_high)
            if free(x, y):
                return [round(float(x), 2), round(float(y), 2), 2.8]
    for _ in range(count):
        trips.append((point(52., 64.), point(110., 123.)))
    return trips


def fly_one(job):
    algorithm, model, speed, start, goal = job
    logging.disable(logging.CRITICAL)
    if "rospy" not in sys.modules:
        install_fake_ros()
    r = fly(Course(ROOT / "Training/results/course"), start, goal, algorithm, speed, planner_params(algorithm, model))
    return dict(r, path=None, start=start, goal=goal)


def sweep(args):
    trips = random_trips(Course(ROOT / "Training/results/course"), args.trips, args.seed)
    jobs = [(a, args.model, args.speed, s, g) for a in args.algorithm for s, g in trips]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(fly_one, jobs))
    print(f"{args.trips} random trips, seed {args.seed}, {args.speed} m/s")
    by = {a: results[i * args.trips:(i + 1) * args.trips] for i, a in enumerate(args.algorithm)}
    shared = [i for i in range(args.trips) if all(by[a][i]["arrived"] for a in by)]
    for a, rows in by.items():
        mean = lambda key: np.mean([rows[i][key] for i in shared]) if shared else float("nan")
        print(f"{a:>10}: arrived {sum(r['arrived'] for r in rows)}/{len(rows)} | trips with a safety-check stop "
              f"{sum(r['stops'] > 0 for r in rows)} | rejected segments {sum(sum(r['rejections'].values()) for r in rows)} | "
              f"on the {len(shared)} trips all finished: {mean('seconds'):.0f} s, {mean('length'):.1f} m")
        for r in rows:
            if not r["arrived"]:
                print(f"{'':>12}failed {r['start'][:2]} -> {r['goal'][:2]}: {r['terminal']} at "
                      f"({r['end'][0]:.1f}, {r['end'][1]:.1f}) after {r['seconds']:.0f} s")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("algorithm", nargs="+", choices=("ppo", "astar", "heuristic", "dstar_lite"))
    parser.add_argument("--model")
    parser.add_argument("--speed", type=float, default=.4)
    parser.add_argument("--start", type=float, nargs=3, default=[34., 55., 2.8])
    parser.add_argument("--goal", type=float, nargs=3, default=[34., 119.5, 2.8])
    parser.add_argument("--map", action="store_true", help="draw the flown path over the course")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--trips", type=int, default=0, help="fly this many random trips instead of one")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args()
    if args.trips:
        return sweep(args)
    for algorithm in args.algorithm:
        single(args, algorithm)


def single(args, algorithm):
    logging.disable(logging.CRITICAL)
    wall = time.perf_counter()
    install_fake_ros()
    course = Course(ROOT / "Training/results/course")
    r = fly(course, args.start, args.goal, algorithm, args.speed, planner_params(algorithm, args.model),
            verbose=args.verbose)
    print(f"{algorithm}: {'ARRIVED' if r['arrived'] else 'DID NOT ARRIVE (' + str(r['terminal']) + ')'} "
          f"after {r['seconds']:.0f} s, {r['length']:.1f} m flown, ended at "
          f"({', '.join(f'{v:.1f}' for v in r['end'])}); safety-check stops: {r['stops']}; "
          f"executor rejections: {dict(r['rejections'])} [{time.perf_counter() - wall:.0f} s to simulate]")
    print("  controller states:", dict(r["reasons"].most_common(6)))
    if args.map:
        ox, oy, oz = course.origin
        solid = (course.cells[:, :, 5 - oz:14 - oz] == 2).any(2)
        flown = {(int(x // .5), int(y // .5)) for x, y, _ in r["path"]}
        for j in range(244, 106, -1):
            print(f"{j * .5:6.1f} " + "".join(
                "*" if (i, j) in flown else "#" if solid[i * 2 - ox:i * 2 - ox + 2, j * 2 - oy:j * 2 - oy + 2].any() else "."
                for i in range(42, 106)))


if __name__ == "__main__":
    main()
