"""Fly the TwoWarehouseDelivery course offline with the real ROS motion controller.

Runs drone_sorting's MotionController unchanged against occupancy cells exported from the
Unity scene (CourseVoxelDump.Run), its traffic (DynamicForklift and DoorCrossing's rules) and a stand-in for
Unity's trajectory executor that enforces the same segment rules. ROS itself is replaced by a simulated clock and topics,
so transport delays, physics and the mission node are NOT covered. Cells behind obstacles are hidden as in the scene
(visibility/, needs UNITY or DOTNET set); DRONE_VISIBILITY=ideal shows everything, as the scene did before 2026-12-27.

  python Training/ppo_avoidance/fly_course.py ppo [--model MODEL.onnx] [--speed 1.6]
  python Training/ppo_avoidance/fly_course.py astar
  python Training/ppo_avoidance/fly_course.py teacher   # knows the traffic's future; see teacher.py
  python Training/ppo_avoidance/fly_course.py student --model Training/results/student/history   # copies the teacher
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
import copy
from collections import Counter, deque
from dataclasses import replace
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
            # A fixed, typical planning time: the dynamic profile depends on it, and wall time would vary with load.
            self.completed.append(replace(self.compute(request), seconds=.005))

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


_visible = None


def visible(*grid):
    """Hide cells behind obstacles, with one helper per worker process."""
    global _visible
    if _visible is None:
        import visibility
        _visible = visibility.Filter()
    return _visible(*grid)


class LeftCourse(RuntimeError):
    pass


class Course:
    def __init__(self, folder):
        meta = json.loads((folder / "cells.json").read_text())
        self.origin = np.array(meta["origin"])
        self.cells = np.fromfile(folder / "cells.bin", np.uint8).reshape(meta["shape"])

        self.traffic = meta["traffic"]

    def snapshot(self, position, sequence, movers):
        low = np.floor(np.array(position) / .25).astype(int) - (24, 24, 12)
        a = low - self.origin
        a[2] = max(a[2], 0)  # nothing is below the floor
        low = a + self.origin
        window = self.cells[a[0]:a[0] + 48, a[1]:a[1] + 48, a[2]:a[2] + 24]
        if min(a) < 0 or window.shape != (48, 48, 24):
            raise LeftCourse(f"left the exported course at {position}")
        window = window.copy()
        indices, velocities = np.zeros(window.shape, "<u2"), [(0., 0., 0.), (0., 0., 0.)]
        for f in movers:
            reached = f.cells(low, window.shape)
            if reached is None:
                continue
            cells, inside = reached
            window[cells] = np.where(inside, 2, window[cells])
            if f.velocity.any():
                indices[cells] = np.where(inside, len(velocities), indices[cells])
                velocities.append(tuple(float(v) for v in f.velocity))
        if os.environ.get("DRONE_VISIBILITY", "occluded") == "occluded":
            window, indices, velocities = visible(position, low, window, indices, velocities)
        return json.dumps(dict(
            version=2, velocity_indices=base64.b64encode(indices.tobytes()).decode(),
            velocities=[dict(x=v[0], y=v[1], z=v[2], valid=i != 1) for i, v in enumerate(velocities)],
            frame="warehouse", resolution=.25, shape=[48, 48, 24], origin=[int(v) for v in low],
            session="sim", reset_sequence=0, sequence=sequence, stamp=CLOCK[0], loaded=True,
            geometry=[dict(bounds=b) for b in LOADED_BOXES],
            states=base64.b64encode(window.tobytes()).decode()))


class CrossingPrediction:
    """CrossingPrediction.cs in ROS axes: launch when the drone should reach the lane in `lead` seconds, or, on a
    detour, when it comes near the lane."""

    def __init__(self, spec):
        self.approach = [np.array(p, float) for p in spec["approach"]]
        self.lead, self.advance = spec["trigger_seconds"], spec.get("advance_seconds", 0.)
        self.initial = spec.get("initial_speed", 0.)
        self.near, self.near_seconds = spec.get("fallback_radius", 0.), spec.get("fallback_seconds", 0.)
        self.previous, self.velocity, self.step = None, np.zeros(2), np.zeros(2)
        self.elapsed = self.speed = self.launch = self.crossing = 0.
        self.eta = math.inf

    def due(self, drone, dt, start, end, lane, speed, radius=0., half=0., reverse=0., fixed=False):
        self.eta = math.inf
        p = np.array(drone[:2], float)
        if self.previous is None:
            self.previous = p
            return False
        step, self.previous = p - self.previous, p
        self.step = step
        self.elapsed = min(.32, self.elapsed + dt)
        self.velocity = self.velocity + (step / dt - self.velocity) * dt / self.elapsed
        self.speed = float(np.hypot(*self.velocity))
        if p[1] >= lane or self.speed < .02 or not step.any():
            return False
        distance, x = math.inf, p[0]
        if step[1] > 0 and self.velocity[1] >= .02:
            distance = (lane - p[1]) * self.speed / self.velocity[1]
            x += self.velocity[0] * (lane - p[1]) / self.velocity[1]
        tail, best = 0., 1.
        for a, b in reversed(list(zip(self.approach, self.approach[1:]))):
            length = float(np.hypot(*(b - a)))
            along = (b - a) / length
            projection = float((p - a) @ along)
            error = p - (a + along * projection)
            if 0 <= projection <= length and error @ error < best and self.velocity @ along > .85 * self.speed:
                best, distance, x = float(error @ error), tail + length - projection, self.approach[-1][0] + error[0]
            tail += length
        begin = start + radius
        low, high = min(begin - reverse, end), max(begin, end)
        self.crossing = min(max(x, low), high)
        if math.isinf(distance) or abs(x - self.crossing) > half:
            if self.near <= 0:
                return False
            self.crossing = min(max(p[0], low), high)
            gap = np.array((self.crossing, lane)) - p
            if gap @ gap > self.near ** 2 or gap @ step <= 0:
                return False
            path = radius * math.pi / 2 + abs(self.crossing - begin)
            self.launch = min(max(path / (self.near_seconds or self.lead), .1), speed)
            return True
        self.eta = distance / self.speed
        path = radius * math.pi / 2 + abs(self.crossing - begin)
        if self.eta > (path / speed if fixed else self.lead) + self.advance:
            return False
        if fixed:
            self.launch = speed
        elif self.initial > 0:
            self.launch = min(self.initial, speed)
        else:
            self.launch = min(max(path / max(.01, self.eta - self.advance), .1), speed)
        return True


class Mover:
    """DynamicForklift, or one collider of DoorCrossing's worker, in ROS axes. One crossing per trip."""

    PARTS = [(np.array(b[:3]), np.array(b[3:])) for b in LOADED_BOXES]  # the loaded drone, no margin

    def __init__(self, spec):
        self.spec = spec
        lo, hi = np.array(spec["lo"], float), np.array(spec["hi"], float)
        self.home, self.half = (lo + hi) / 2, (hi - lo) / 2
        self.centre, self.velocity, self.yaw = self.home.copy(), np.zeros(3), 0.
        self.prediction, self.recheck = CrossingPrediction(spec), None
        self.phase, self.progress, self.wait, self.direction = 0, 0., 0., math.copysign(1., spec["travel"][0])
        self.length = spec["turn_radius"] * math.pi / 2 + abs(spec["travel"][0] - spec["turn_radius"])
        self.length += spec.get("exit_distance", 0.)

    def box(self):
        c, s = abs(math.cos(self.yaw)), abs(math.sin(self.yaw))
        half = np.array((c * self.half[0] + s * self.half[1], s * self.half[0] + c * self.half[1], self.half[2]))
        return self.centre - half, self.centre + half

    def overlaps(self, centre, half):
        """Flat test of world-aligned rectangles against this one's turned footprint."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = centre[0] - self.centre[0], centre[1] - self.centre[1]
        return ((np.abs(x * c + y * s) < self.half[0] + half[0] * abs(c) + half[1] * abs(s))
                & (np.abs(y * c - x * s) < self.half[1] + half[0] * abs(s) + half[1] * abs(c)))

    def cells(self, low, shape):
        """The window's slices this box reaches, and which of those cells it occupies."""
        lo, hi = self.box()
        first = np.maximum(np.floor(lo / .25 + 1e-4).astype(int) - low, 0)
        last = np.minimum(np.ceil(hi / .25 - 1e-4).astype(int) - low, shape)
        if (last <= first).any():
            return None
        x, y = ((np.arange(first[i], last[i]) + low[i] + .5) * .25 for i in (0, 1))
        inside = True if self.yaw == 0. else self.overlaps((x[:, None], y[None]), (.125, .125))[:, :, None]
        return tuple(slice(i, j) for i, j in zip(first, last)), inside

    def touches(self, drone):
        lo, hi = self.box()
        for below, above in self.PARTS:
            a, b = np.array(drone) + below, np.array(drone) + above
            if np.all(b > lo) and np.all(a < hi) and self.overlaps((a + b) / 2, (b - a) / 2):
                return True
        return False

    def due(self, prediction, drone, dt):
        s = self.spec
        start = s.get("lane", self.home)  # the worker's body follows the flag's prediction
        half = float(self.box()[1][0] - self.centre[0]) if s["half_width"] else 0.  # changes while it turns
        return prediction.due(drone, dt, start[0], start[0] + s["travel"][0], start[1] - s["turn_radius"], s["speed"],
                              s["turn_radius"], half, s["reverse_range"], fixed="door" in s)

    def near_door(self, drone):
        """DoorCrossing's fallback: a detour that points past the crossing but closes in on the door."""
        s, step = self.spec, self.prediction.step
        if "door" not in s or not math.isinf(self.prediction.eta) or not step.any() or drone[1] >= s["lane"][1]:
            return False
        gap = np.array(s["door"]) - np.array(drone[:2], float)
        return gap @ gap <= s["door_radius"] ** 2 and (gap + step) @ (gap + step) > gap @ gap

    def adjust(self, drone, dt):
        """DynamicForklift.AdjustSpeed: one speed change during the approach, from a fresh estimate."""
        estimate, s = self.recheck, self.spec
        if not self.due(estimate, drone, dt) or estimate.eta > s["recheck_seconds"]:
            return
        self.recheck = None
        straight = self.direction * (estimate.crossing - (self.home[0] + s["turn_radius"]))
        remaining = s["turn_radius"] * math.pi / 2 + straight - self.progress
        seconds = estimate.eta - self.prediction.advance
        if straight >= 0 and remaining > 0 and seconds > 0:
            self.prediction.launch = min(max(remaining / seconds, .1), s["speed"])

    def advance(self, drone, dt):
        s, self.velocity = self.spec, np.zeros(3)
        radius = s["turn_radius"]
        if self.phase == 0:
            if not self.due(self.prediction, drone, dt):
                if not self.near_door(drone):
                    return
                self.prediction.launch = s["speed"]
            if s["reverse_range"] and self.prediction.crossing < self.home[0]:
                self.direction, self.length = -1., s["reverse_range"]
            if self.prediction.eta > s.get("recheck_seconds", math.inf) or (
                    "recheck_seconds" in s and math.isinf(self.prediction.eta)):
                self.recheck = copy.copy(self.prediction)
            self.phase = 1
        elif self.phase == 1 and self.recheck is not None:
            self.adjust(drone, dt)
        if self.phase == 1:
            self.progress = min(self.length, self.progress + dt * self.prediction.launch)
            if self.progress >= self.length:
                self.phase, self.wait = (4 if s["stop_at_end"] else 2), s["hold"]
        elif self.phase == 2:
            self.wait -= dt
            self.phase = 3 if self.wait <= 0 else 2
        elif self.phase == 3:
            self.progress = max(0., self.progress - dt * s["speed"])
            self.phase = 4 if self.progress <= 0 else 3
        at = self.home + (self.direction * self.progress, 0., 0.)
        if radius:
            self.yaw = min(self.progress / radius, math.pi / 2)
            at = self.home + (radius * (1 - math.cos(self.yaw)) + max(0., self.progress - radius * math.pi / 2),
                              -radius * math.sin(self.yaw), 0.)
        self.velocity, self.centre = (at - self.centre) / dt, at


class Executor:
    """DroneCommandSubscriber's segment rules, without the retired linear speed profile."""

    def __init__(self, position):
        self.position, self.queue = tuple(position), deque()
        self.sequence, self.stopped, self.explicit, self.chain = 0, True, False, None
        self.dynamic, self.speed = False, 0.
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
        shared = p.get("dynamic", False) or p.get("emergency", False)
        if shared and (p["speed"] > 2. or (p.get("emergency") and p.get("steering")) or self.seconds()
                       + math.dist(start, end) / p["speed"] > p["expires_ms"] / 1000. - CLOCK[0] + 1e-4):
            return self.stop("invalid_shared_motion")
        if p.get("emergency"):
            chain = "emergency"  # any 3D direction
        elif p.get("steering"):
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
        if not p["restart"] and p.get("dynamic", False) != self.dynamic:
            return self.stop("profile_changed_without_stop")
        if not p["restart"] and not self.dynamic and p["speed"] != self.speed:
            return self.stop("invalid_constant_speed")
        self.stopped, self.explicit, self.chain = False, False, chain
        self.dynamic, self.speed = p.get("dynamic", False), p["speed"]
        self.queue.append((end, p["speed"], p["expires_ms"], p.get("finish", False)))

    def remaining(self):
        total, at = 0., self.position
        for end, *_ in self.queue:
            total, at = total + math.dist(at, end), end
        return total

    def seconds(self):
        total, at = 0., self.position
        for end, speed, *_ in self.queue:
            total, at = total + math.dist(at, end) / speed, end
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
            constant_chain_v1=True, shared_motion_v1=True, simulation_time=CLOCK[0], actual_speed=0.,
            stamp_ms=int(CLOCK[0] * 1000), queued_segments=len(self.queue),
            remaining_distance=self.remaining(), position=dict(zip("xyz", self.position))))


def fly(course, start, goal, algorithm, speed, params, limit=300., verbose=False, traffic=None):
    from drone_sorting.control.motion_controller import MotionController
    from drone_sorting.interfaces import ros_topics
    movers = [Mover(s) for s in (course.traffic if traffic is None else traffic)]
    if algorithm == "teacher":  # offline only: it sees the movers themselves
        import teacher
        teacher.install(course, movers)
        algorithm = "ppo"
    elif algorithm == "student":  # copies the teacher from what the drone itself senses; see student.py
        import student
        student.install()
        if student.StudentPlanner.recorder is not None:
            student.StudentPlanner.recorder.attach(course, movers)
        algorithm = "transformer"
    else:
        for name in ("teacher", "student"):
            if name in sys.modules:
                sys.modules[name].uninstall()
    PARAMS.clear()
    PARAMS.update({"~algorithm": algorithm, "~destination": list(goal), "~speed": speed,
                   "~motion_profile": "constant", "~loaded_navigation": True, **params})
    OUTBOX.clear()
    CLOCK[0] += 10.
    node, unit = MotionController(), Executor(start)
    contact = None
    began, path, reasons, tick, last = CLOCK[0], [tuple(start)], Counter(), 0, None
    while CLOCK[0] - began < limit:
        if tick % 10 == 0:  # 10 Hz occupancy
            try:
                node.receive_grid(Message(course.snapshot(unit.position, tick, movers)))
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
            for f in movers:
                f.advance(unit.position, .02)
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
                reasons=reasons, rejections=unit.rejections, end=unit.position, contact=contact, starved=unit.starved,
                launched=[f.spec["name"] for f in movers if f.phase],
                stops=reasons["fresh_stopping_sweep_blocked"])


def planner_params(algorithm, model):
    if algorithm in ("student", "transformer"):
        path = "student" if algorithm == "student" else ROOT / "ROS1/package/models/ppo_history"
        return {"~transformer": dict(model=str(model or path), decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}
    if algorithm == "teacher":
        return {"~ppo_contract": "shared_move_wait_v1",
                "~ppo": dict(model=str(model or algorithm), decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}
    if algorithm != "ppo":
        return {}
    path = model or str(ROOT / "ROS1/package/models/ppo_traffic.onnx")
    return {"~ppo_contract": "traffic_v1",
            "~ppo": dict(model=path, decision_s=.1, segment_m=.25, goal_radius_m=1., stall_s=30.)}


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
    """The scene's traffic at other speeds and lead times, so trips meet it differently."""
    rng, crossings = np.random.default_rng(seed), {}
    result = []
    for s in course.traffic:  # the worker's parts share one draw
        speed, lead = crossings.setdefault(tuple(s.get("lane", s["lo"])), (rng.uniform(.6, 1.1), rng.uniform(.6, 1.2)))
        result.append(dict(s, speed=s["speed"] * speed, trigger_seconds=s["trigger_seconds"] * lead,
                           initial_speed=s.get("initial_speed", 0.) * speed))
    return result


def fly_one(job):
    algorithm, model, speed, start, goal, variation, *params = job  # then parameters that differ from the usual
    logging.disable(logging.CRITICAL)
    if "rospy" not in sys.modules:
        install_fake_ros()
    course = Course(ROOT / "Training/results/course")
    traffic = None if variation is None else varied_traffic(course, variation)
    r = fly(course, start, goal, algorithm, speed, {**planner_params(algorithm, model), **(params[0] if params else {})},
            traffic=traffic)
    return dict(r, path=None, start=start, goal=goal)


def sweep(args):
    trips = random_trips(Course(ROOT / "Training/results/course"), args.trips, args.seed)
    if args.mission:  # the real mission, a few centimetres and moments apart
        rng = np.random.default_rng(args.seed)
        trips = [([round(34. + rng.uniform(-.4, .4), 3), round(50. + rng.uniform(-.4, .4), 3), 2.8], [34., 143.5, 2.8])
                 for _ in range(args.trips)]
        args.scene_traffic = True
    jobs = [(a, args.model, args.speed, s, g, None if args.scene_traffic else args.seed * 1000 + i,
             {"~motion_profile": args.profile})
            for a in args.algorithm for i, (s, g) in enumerate(trips)]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(fly_one, jobs))
    print(f"{args.trips} {'mission' if args.mission else 'random'} trips, seed {args.seed}, {args.speed} m/s {args.profile}")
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
    parser.add_argument("algorithm", nargs="+", choices=("transformer", "ppo", "astar", "heuristic", "dstar_lite", "teacher", "student"))
    parser.add_argument("--model")
    parser.add_argument("--speed", type=float)
    parser.add_argument("--start", type=float, nargs=3, default=[34., 50., 3.])
    parser.add_argument("--goal", type=float, nargs=3, default=[34., 143.5, 2.8])
    parser.add_argument("--map", action="store_true", help="draw the flown path over the course")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--trips", type=int, default=0, help="fly this many random trips instead of one")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--mission", action="store_true", help="trips repeat the mission route with small start offsets")
    parser.add_argument("--scene-traffic", action="store_true", help="keep the scene's exact traffic timing on every trip")
    parser.add_argument("--profile", choices=("constant", "dynamic"), default="constant",
                        help="dynamic slows for corners and poor visibility; warehouse.launch uses it")
    parser.add_argument("--workers", type=int, default=20)
    args = parser.parse_args()
    transformer = any(a in ("student", "transformer") for a in args.algorithm)
    if args.speed is None:
        args.speed = 1.4 if transformer else (1.6 if "ppo" in args.algorithm else .4)
    if "ppo" in args.algorithm and not .6 <= args.speed <= 2.:
        parser.error("traffic_v1 requires 0.6 to 2.0 m/s")
    if transformer and not 1.2 <= args.speed <= 2.:
        parser.error("transformer requires 1.2 to 2.0 m/s")
    if args.trips:
        return sweep(args)
    for algorithm in args.algorithm:
        single(args, algorithm)


def single(args, algorithm):
    logging.disable(logging.CRITICAL)
    wall = time.perf_counter()
    install_fake_ros()
    course = Course(ROOT / "Training/results/course")
    r = fly(course, args.start, args.goal, algorithm, args.speed, {**planner_params(algorithm, args.model), "~motion_profile": args.profile},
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
