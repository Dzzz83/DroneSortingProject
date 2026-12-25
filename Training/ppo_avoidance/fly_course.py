"""Fly the TwoWarehouseDelivery course offline with the real ROS motion controller.

Runs drone_sorting's MotionController unchanged against occupancy cells exported from the
Unity scene (CourseVoxelDump.Run), its forklifts (DynamicForklift's rules) and a stand-in for
Unity's trajectory executor that enforces the same segment rules. ROS itself is replaced by a simulated clock and topics,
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
import os
import sys
import time
import types
from concurrent.futures import ProcessPoolExecutor
from collections import Counter, deque
from pathlib import Path

for _threads in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(_threads, "1")  # many workers; each needs one thread and little memory
import numpy as np  # noqa: E402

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


    # Plan in line with simulated time; live, a worker thread does this in a few milliseconds.
    from drone_sorting.control import motion_controller

    class InlineWorker:
        def __init__(self, compute, wake):
            self.compute, self.completed = compute, []

        def submit(self, request):
            self.completed.append(self.compute(request))

        def observe(self, observation):
            self.compute.observe(observation)

        def take(self):
            completed, self.completed = self.completed, []
            return completed

        def cancel_pending(self):
            self.completed = []

        def take_observation_error(self):
            return None

        def close(self):
            pass
    motion_controller.PlanningWorker = InlineWorker


class LeftCourse(RuntimeError):
    pass


class Course:
    def __init__(self, folder):
        meta = json.loads((folder / "cells.json").read_text())
        self.origin = np.array(meta["origin"])
        self.cells = np.fromfile(folder / "cells.bin", np.uint8).reshape(meta["shape"])

        self.traffic = meta["traffic"]

    def snapshot(self, position, sequence, forklifts):
        low = np.floor(np.array(position) / .25).astype(int) - (24, 24, 12)
        a = low - self.origin
        a[2] = max(a[2], 0)  # nothing is below the floor
        low = a + self.origin
        window = self.cells[a[0]:a[0] + 48, a[1]:a[1] + 48, a[2]:a[2] + 24]
        if min(a) < 0 or window.shape != (48, 48, 24):
            raise LeftCourse(f"left the exported course at {position}")
        window = window.copy()
        indices, velocities = np.zeros(window.shape, "<u2"), [(0., 0., 0.), (0., 0., 0.)]
        for f in forklifts:
            lo, hi = f.box()
            first = np.maximum(np.floor(lo / .25 + 1e-4).astype(int) - low, 0)
            last = np.maximum(np.ceil(hi / .25 - 1e-4).astype(int) - low, 0)
            cells = tuple(slice(i, j) for i, j in zip(first, last))
            window[cells] = 2
            if f.velocity.any():
                indices[cells] = len(velocities)
                velocities.append(tuple(float(v) for v in f.velocity))
        return json.dumps(dict(
            version=2, velocity_indices=base64.b64encode(indices.tobytes()).decode(),
            velocities=[dict(x=v[0], y=v[1], z=v[2], valid=i != 1) for i, v in enumerate(velocities)],
            frame="warehouse", resolution=.25, shape=[48, 48, 24], origin=[int(v) for v in low],
            session="sim", reset_sequence=0, sequence=sequence, stamp=CLOCK[0], loaded=True,
            geometry=[dict(bounds=b) for b in LOADED_BOXES],
            states=base64.b64encode(window.tobytes()).decode()))


class Forklift:
    """DynamicForklift in ROS axes: sets off as the drone comes near, then returns or parks."""

    BODY = np.array((1.33, 1.33, 1.25)), np.array((1.33, 1.33, .522))  # the loaded drone, no margin

    def __init__(self, spec):
        self.spec = spec
        self.lo, self.hi, self.travel = (np.array(spec[k], float) for k in ("lo", "hi", "travel"))
        self.velocity = np.zeros(3)
        self.progress = self.approach = self.wait = 0.
        self.outbound_duration = None
        self.phase, self.armed, self.previous = 0, False, None

    def box(self):
        offset = self.travel * self.progress
        return self.lo + offset, self.hi + offset

    def advance(self, drone, dt):
        s, old = self.spec, self.progress
        if self.previous is not None:
            forward = (drone[1] - self.previous) / dt
            self.approach += (forward - self.approach) * (1 - math.exp(-dt / .35))
            lo, hi = self.box()
            distance = (lo[1] + hi[1]) / 2 - drone[1]
            duration = np.linalg.norm(self.travel) / s["speed"]
            eta = distance / self.approach if self.approach > .05 else math.inf
            near = 0 < distance <= s["max_trigger"] and forward > .02
            trigger = s.get("trigger_seconds", duration / 2 + s["lead"])
            if self.phase == 0 and near and (eta <= trigger or distance <= s["min_trigger"]):
                if s.get("reverse_range") and drone[0] < (lo[0] + hi[0]) / 2:
                    self.travel[0] = -s["reverse_range"]
                    duration = np.linalg.norm(self.travel) / s["speed"]
                if "trigger_seconds" in s and not s.get("turn_radius"):
                    reach = abs(self.travel[0])
                    gap = abs(drone[0] - (lo[0] + hi[0]) / 2)
                    speed = min(s["speed"], max(.1, gap / max(.01, eta)))
                    self.outbound_duration = reach / speed
                self.phase = 1
            if self.phase == 1:
                duration = self.outbound_duration or duration
                self.progress = min(1., self.progress + dt / duration)
                if self.progress >= 1.:
                    self.phase, self.wait = (4 if s["stop_at_end"] else 2), s["hold"]
            elif self.phase == 2:
                self.wait -= dt
                self.phase = 3 if self.wait <= 0 else 2
            elif self.phase == 3:
                self.progress = max(0., self.progress - dt / duration)
                self.phase = 4 if self.progress <= 0 else 3
        self.previous = drone[1]
        self.velocity = self.travel * ((self.progress - old) / dt)

    def touches(self, drone):
        lo, hi = self.box()
        p = np.array(drone)
        return bool(np.all(p + self.BODY[1] > lo) and np.all(p - self.BODY[0] < hi))


class Executor:
    """DroneCommandSubscriber's segment rules for constant-speed chains."""

    def __init__(self, position):
        self.position, self.queue = tuple(position), deque()
        self.sequence, self.stopped, self.explicit, self.chain = 0, True, False, None
        self.rejections, self.starved = Counter(), 0

    def stop(self, reason, explicit=False):
        if explicit is False:
            self.rejections[reason] += 1
        self.queue.clear()
        self.stopped, self.explicit, self.chain = True, bool(explicit), None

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
        self.queue.append((end, p["speed"], p["expires_ms"], p.get("finish", False)))

    def remaining(self):
        total, at = 0., self.position
        for end, *_ in self.queue:
            total, at = total + math.dist(at, end), end
        return total

    def advance(self, dt):
        while self.queue and dt > 1e-12:
            end, speed, expiry, finish = self.queue[0]
            if CLOCK[0] * 1000 >= expiry:
                return self.stop("segment_expired")
            gap = math.dist(self.position, end)
            used = min(dt, gap / speed)
            dt -= used
            if used * speed >= gap - 1e-12:
                self.position = end
                self.queue.popleft()
                if finish:
                    return self.stop("", explicit=None)
                if not self.queue:
                    self.starved += 1
                    return self.stop("starved")
            else:
                f = used * speed / gap
                self.position = tuple(a + (b - a) * f for a, b in zip(self.position, end))

    def status(self):
        return json.dumps(dict(
            session="sim", reset_sequence=0, sequence=self.sequence, stopped=self.stopped,
            constant_chain_v1=True, simulation_time=CLOCK[0], actual_speed=0.,
            stamp_ms=int(CLOCK[0] * 1000), queued_segments=len(self.queue),
            remaining_distance=self.remaining(), position=dict(zip("xyz", self.position))))


def fly(course, start, goal, algorithm, speed, params, limit=300., verbose=False, traffic=None):
    from drone_sorting.control.motion_controller import MotionController
    from drone_sorting.interfaces import ros_topics
    PARAMS.clear()
    PARAMS.update({"~algorithm": algorithm, "~destination": list(goal), "~speed": speed,
                   "~motion_profile": "constant", "~loaded_navigation": True, **params})
    OUTBOX.clear()
    CLOCK[0] += 10.
    node, unit = MotionController(), Executor(start)
    forklifts, contact, closest = [Forklift(s) for s in (course.traffic if traffic is None else traffic)], None, math.inf
    began, path, reasons, tick, last = CLOCK[0], [tuple(start)], Counter(), 0, None
    while CLOCK[0] - began < limit:
        if tick % 10 == 0:  # 10 Hz occupancy
            try:
                node.receive_grid(Message(course.snapshot(unit.position, tick, forklifts)))
            except LeftCourse:
                node.terminal = "left the exported map"
                break
            node.receive_course(Message(json.dumps(dict(
                reset_sequence=0, package_attached=True, collision_observed=False, unity_session_id="sim"))))
        node.receive_feedback(Message(unit.status()))
        if tick % 2 == 0:  # it wakes on every status and snapshot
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
        if tick % 2 == 0:  # 50 Hz physics
            for f in forklifts:
                f.advance(unit.position, .02)
                if f.velocity.any():
                    closest = min(closest, math.dist(unit.position[:2], sum(f.box())[:2] / 2))
                if f.touches(unit.position):
                    contact = f.spec["name"]
            if contact:
                node.terminal = "hit by " + contact
                break
        if math.dist(path[-1], unit.position) > .1:
            path.append(unit.position)
        tick += 1
    return dict(arrived=node.terminal == "ARRIVED", terminal=node.terminal, seconds=CLOCK[0] - began,
                length=sum(math.dist(a, b) for a, b in zip(path, path[1:])), path=path,
                reasons=reasons, rejections=unit.rejections, end=unit.position, contact=contact, starved=unit.starved, closest=closest,
                stops=reasons["fresh_stopping_sweep_blocked"])


def planner_params(algorithm, model):
    if algorithm != "ppo":
        return {}
    import onnxruntime
    inputs = onnxruntime.InferenceSession(str(model or ROOT / "ROS1/package/models/ppo_avoidance.onnx"),
                                          providers=["CPUExecutionProvider"]).get_inputs()
    contract = {"~ppo_contract": "traffic_v1"} if inputs[0].shape[-1] > 39 else {}
    return {**contract, "~ppo": dict(model=model or str(ROOT / "ROS1/package/models/ppo_avoidance.onnx"),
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
    for _ in range(count):  # goals keep the distribution of the earlier, shorter yard
        trips.append((point(52., 64.), point(134., 147.)))
    return trips


def varied_traffic(course, seed):
    """The scene's forklifts at other speeds and timings, so trips meet them differently."""
    rng = np.random.default_rng(seed)
    return [dict(s, speed=s["speed"] * rng.uniform(.6, 1.3), lead=s["lead"] * rng.uniform(.3, 1.5),
                 max_trigger=s["max_trigger"] * rng.uniform(.6, 1.3)) for s in course.traffic]


def fly_one(job):
    algorithm, model, speed, start, goal, variation = job
    logging.disable(logging.CRITICAL)
    if "rospy" not in sys.modules:
        install_fake_ros()
    course = Course(ROOT / "Training/results/course")
    traffic = None if variation is None else varied_traffic(course, variation)
    r = fly(course, start, goal, algorithm, speed, planner_params(algorithm, model), traffic=traffic)
    return dict(r, path=None, start=start, goal=goal)


def sweep(args):
    trips = random_trips(Course(ROOT / "Training/results/course"), args.trips, args.seed)
    if args.mission:  # the real mission, a few centimetres and moments apart
        rng = np.random.default_rng(args.seed)
        trips = [([round(34. + rng.uniform(-.4, .4), 3), round(50. + rng.uniform(-.4, .4), 3), 2.8], [34., 143.5, 2.8])
                 for _ in range(args.trips)]
        args.scene_traffic = True
    jobs = [(a, args.model, args.speed, s, g, None if args.scene_traffic else args.seed * 1000 + i)
            for a in args.algorithm for i, (s, g) in enumerate(trips)]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(fly_one, jobs))
    print(f"{args.trips} {'mission' if args.mission else 'random'} trips, seed {args.seed}, {args.speed} m/s")
    by = {a: results[i * args.trips:(i + 1) * args.trips] for i, a in enumerate(args.algorithm)}
    shared = [i for i in range(args.trips) if all(by[a][i]["arrived"] for a in by)]
    for a, rows in by.items():
        mean = lambda key: np.mean([rows[i][key] for i in shared]) if shared else float("nan")
        print(f"{a:>10}: arrived {sum(r['arrived'] for r in rows)}/{len(rows)} | hit {sum(bool(r['contact']) for r in rows)} | trips with a safety-check stop "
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
    parser.add_argument("--start", type=float, nargs=3, default=[34., 50., 3.])
    parser.add_argument("--goal", type=float, nargs=3, default=[34., 143.5, 2.8])
    parser.add_argument("--map", action="store_true", help="draw the flown path over the course")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--trips", type=int, default=0, help="fly this many random trips instead of one")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--mission", action="store_true", help="trips repeat the mission route with small start offsets")
    parser.add_argument("--scene-traffic", action="store_true", help="keep the scene's exact forklift timing on every trip")
    parser.add_argument("--workers", type=int, default=20)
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
        for j in range(300, 90, -1):
            print(f"{j * .5:6.1f} " + "".join(
                "*" if (i, j) in flown else "#" if solid[i * 2 - ox:i * 2 - ox + 2, j * 2 - oy:j * 2 - oy + 2].any() else "."
                for i in range(42, 106)))


if __name__ == "__main__":
    main()
