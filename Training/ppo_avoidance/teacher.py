"""A teacher for the warehouse's timed traffic. OFFLINE ONLY: it reads the whole map and every truck's true future.

It flies through the real MotionController under PPO's limits (constant speed, 120 deg/s, 10 Hz, same safety box) and
adds one action, wait. It answers from any position, so it can also correct a student that has drifted.

  python Training/ppo_avoidance/fly_course.py teacher --speed 1.2 --trips 40 --seed 90
"""
import copy
import math
from types import SimpleNamespace

import numpy as np

from drone_sorting.control import planning_worker
from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.local_planner import PlanResult
from drone_sorting.mapping.ppo_move_wait import MoveWaitPlanner
from drone_sorting.mapping.ppo_planner import PpoPlanner
from drone_sorting.mapping.ppo_policy import MAX_TURN_RATE, volumes_free, wrap

CELL = .25
REGION = (14., 68., 45., 150.)       # the yard and both warehouses' delivery side
LOOKAHEAD = 25.                      # seconds of truck movement in one table
HOLD, DEPTH, WIDTH = 2, 20, 300      # the search: decisions per step, steps (4 s), manoeuvres kept
COMMIT = 1.5                         # seconds a manoeuvre is followed before the next search
ACTIONS = np.array([(t, 1.) for t in (-1., -.5, 0., .5, 1.)] + [(t, 0.) for t in (-1., 0., 1.)])
FRAME = .02                          # the traffic's own physics step
NOTICE = (.6, 1.2, 1.8)             # seconds of warning before a truck arrives
STANDING = .26                       # a parked truck's grid cells; inside them the controller never moves again
PAD, SOFT = .3, .6                   # metres kept from trucks beyond the safety box: must, and would like
WARNING, LONGEST = 6., 7.2          # seconds before the crossing that trucks set off: usual, and earliest. The drone
                                     # cannot know a truck's own value, so nothing it must copy may depend on it
LINGER = .1                          # a second's wait costs this much more than a second's flight
STUCK = 60.                          # seconds in one place before the trip is given up
INF = np.float32(np.inf)


def neighbours(axis, diagonal):
    """Cheapest next place for each inner cell of a padded table, by straight and diagonal steps."""
    a, d = axis, diagonal
    return (np.minimum(np.minimum(a[2:, 1:-1], a[:-2, 1:-1]), np.minimum(a[1:-1, 2:], a[1:-1, :-2])),
            np.minimum(np.minimum(d[2:, 2:], d[:-2, :-2]), np.minimum(d[2:, :-2], d[:-2, 2:])))


def path_of(mover, seconds):
    """Where a mover will be every FRAME, until it stops for good or the time is up."""
    ghost = copy.copy(mover)
    ghost.prediction, ghost.recheck = copy.copy(mover.prediction), None  # a later speed change is not foreseen
    rows = [(*ghost.centre[:2], ghost.yaw, 0.)]
    while ghost.phase not in (0, 4) and len(rows) * FRAME < seconds:
        ghost.advance((0., 0., 0.), FRAME)
        rows.append((*ghost.centre[:2], ghost.yaw, float(np.hypot(*ghost.velocity[:2]))))
    return np.array(rows), ghost.phase in (0, 4)


def parked(mover):
    """Where a mover that has not launched ends up."""
    s, ghost = mover.spec, copy.copy(mover)
    if s["stop_at_end"]:
        radius = s["turn_radius"]
        ghost.centre = mover.home + (s["travel"][0], -radius, 0.)
        ghost.yaw = math.pi / 2 if radius else 0.
    return np.array([[*ghost.centre[:2], ghost.yaw, 0.]])


class Terrain:
    """Fixed obstacles for one flying height."""

    def __init__(self, course, envelope, height):
        self.envelope, self.height = envelope, height
        self.x = np.arange(REGION[0], REGION[1], CELL) + CELL / 2
        self.y = np.arange(REGION[2], REGION[3], CELL) + CELL / 2
        free = np.pad((course.cells == 1).astype(np.int32), ((1, 0),) * 3).cumsum(0).cumsum(1).cumsum(2)
        self.query = SimpleNamespace(envelope=envelope, resolution=CELL, lower=course.origin, prefix=free)
        z, top = (math.floor((v - side) / CELL) - int(course.origin[2]) for v, side in
                  ((height - envelope.below, -CELL * 1e-6), (height + envelope.above, CELL * 1e-6)))
        self.column = free[:, :, top + 1] - free[:, :, z]  # summed over the box's height
        self.flat, self.layers = np.ascontiguousarray(self.column).ravel(), top + 1 - z
        flat = np.meshgrid(self.x, self.y, indexing="ij")
        grid = np.stack((*flat, np.full(flat[0].shape, height)), axis=2)
        self.free = self.clear(grid.reshape(-1, 3)).reshape(grid.shape[:2])
        room, self.weight = self.free, np.ones(self.free.shape, np.float32)
        for extra in (.5, .2):  # prefer a spare cell or two on each side
            p = np.pad(room, 1)
            room = np.logical_and.reduce([p[1 + i:p.shape[0] - 1 + i, 1 + j:p.shape[1] - 1 + j]
                                          for i in (-1, 0, 1) for j in (-1, 0, 1)])
            self.weight += np.where(room, 0., extra).astype(np.float32)

    def clear(self, points):
        return volumes_free(self.query, points)

    def swept(self, x, y):
        """For paths (one per row, start included): is each step free, counting everything its box passes over?"""
        e, r, epsilon = self.envelope, CELL, CELL * 1e-6
        span = []
        for v, half, k in ((x, e.half_x, 0), (y, e.half_y, 1)):
            low = np.minimum(v[:, 1:], v[:, :-1]) - half + epsilon
            high = np.maximum(v[:, 1:], v[:, :-1]) + half - epsilon
            span.append((np.floor(low / r).astype(int) - self.query.lower[k],
                         np.floor(high / r).astype(int) - self.query.lower[k] + 1))
        (a, A), (b, B) = span
        inside = (a >= 0) & (b >= 0) & (A < self.query.prefix.shape[0]) & (B < self.query.prefix.shape[1])
        a, A, b, B = (np.where(inside, v, 0) for v in (a, A, b, B))
        width = self.column.shape[1]
        a, A = a * width, A * width
        count = (self.flat.take(A + B) - self.flat.take(a + B) - self.flat.take(A + b) + self.flat.take(a + b))
        return inside & (count == (A - a) // width * (B - b) * self.layers)

    def covers(self, mover, row, pad):
        """Cells where the safety box, `pad` wider, would touch this mover."""
        return touching(mover, row, self.x[:, None], self.y[None], self.envelope, pad)

    def at_height(self, mover):
        lo, hi = mover.box()
        return hi[2] > self.height - self.envelope.below and lo[2] < self.height + self.envelope.above


def touching(mover, row, x, y, envelope, pad):
    c, s = np.cos(row[2]), np.sin(row[2])
    dx, dy = x - row[0], y - row[1]
    hx, hy = envelope.half_x + pad, envelope.half_y + pad
    reach_x, reach_y = mover.half[0] + hx * abs(c) + hy * abs(s), mover.half[1] + hx * abs(s) + hy * abs(c)
    square_x = mover.half[0] * abs(c) + mover.half[1] * abs(s) + hx
    square_y = mover.half[0] * abs(s) + mover.half[1] * abs(c) + hy
    return ((np.abs(dx * c + dy * s) < reach_x) & (np.abs(dy * c - dx * s) < reach_y)
            & (np.abs(dx) < square_x) & (np.abs(dy) < square_y))


class Table:
    """Seconds to the target from every cell, at every moment until the traffic settles."""

    def __init__(self, terrain, speed, now, movers, target, extra=0.):
        self.terrain, self.speed, self.began = terrain, speed, now
        self.tick, self.target = CELL / 2 / speed, target
        self.movers = [m for m in movers if terrain.at_height(m)]
        found = [path_of(m, LOOKAHEAD) for m in self.movers]
        self.paths, self.settled = [f[0] for f in found], all(f[1] for f in found)
        self.last = settle(terrain, speed, self.movers, [p[-1] for p in self.paths], target, extra)
        count = int(max((len(p) for p in self.paths), default=1) * FRAME / self.tick) + 2
        q = np.full((count + 3, *(n + 2 for n in terrain.free.shape)), INF, np.float32)
        q[count:, 1:-1, 1:-1] = self.last
        fixed, moving = terrain.free.copy(), []
        for m, p in zip(self.movers, self.paths):
            if len(p) == 1:
                fixed &= ~terrain.covers(m, p[0], PAD)
            else:
                moving.append((m, p))
        value = np.where(np.isfinite(target), target, INF).astype(np.float32)
        for t in range(count - 1, -1, -1):
            free, near = fixed.copy(), 0.
            for m, p in moving:
                row = p[min(int(t * self.tick / FRAME), len(p) - 1)]
                free &= ~terrain.covers(m, row, .05 if row[3] else STANDING)
                near = near + 12. * terrain.covers(m, row, PAD + .1 * row[3])
                near = near + 1.5 * terrain.covers(m, row, PAD + .1 * row[3] + SOFT)
                for ahead in NOTICE:  # turning away takes time, which this table does not know about
                    row = p[min(int((t * self.tick + ahead) / FRAME), len(p) - 1)]
                    near = near + (2. if row[3] else 10.) * terrain.covers(m, row, PAD + .1 * row[3])
            weight = terrain.weight + near + extra
            straight, diagonal = neighbours(q[t + 2], q[t + 3])
            best = np.minimum(np.minimum(straight + 2 * self.tick * weight, diagonal + 3 * self.tick * weight),
                              q[t + 1, 1:-1, 1:-1] + (1. + LINGER + near) * self.tick)
            q[t, 1:-1, 1:-1] = np.where(free, np.minimum(best, value), INF)
        self.q = q

    def row(self, k, seconds):
        p = self.paths[k]
        return p[np.clip((np.asarray(seconds) / FRAME).astype(int), 0, len(p) - 1)]

    def cost(self, x, y, now):
        """Seconds to go from these exact positions at this moment."""
        t = (now - self.began) / self.tick
        u, w = (x - REGION[0]) / CELL - .5, (y - REGION[2]) / CELL - .5
        i, j = np.floor(u).astype(int), np.floor(w).astype(int)
        nx, ny = self.q.shape[1] - 1, self.q.shape[2] - 1
        best = np.full(np.shape(x), np.inf)
        for a in (0, 1):
            for b in (0, 1):  # the table's rim is infinite, so it never leads outside
                gap = np.hypot(i + a - u, j + b - w) * CELL / self.speed
                late = np.clip(np.ceil(t + gap / self.tick - .01).astype(int), 0, len(self.q) - 1)
                best = np.minimum(best, self.q[late, np.clip(i + a + 1, 0, nx), np.clip(j + b + 1, 0, ny)] + gap)
        inside = (x > REGION[0]) & (x < REGION[1]) & (y > REGION[2]) & (y < REGION[3])
        return np.where(inside, best, np.inf)


def onward(table, x, y, heading, now):
    """Seconds to the target from here, counting the turn towards wherever it is best to go next."""
    way = np.arange(16) * math.pi / 8
    reach = 1.5 * CELL
    togo = table.cost(x[:, None] + reach * np.cos(way), y[:, None] + reach * np.sin(way), now + reach / table.speed)
    turn = np.abs(np.angle(np.exp(1j * (way - heading[:, None]))))
    return np.minimum((togo + reach / table.speed + turn / MAX_TURN_RATE).min(1),
                      np.where(table.cost(x, y, now) < .5, 0., np.inf))


def settle(terrain, speed, movers, rows, target, extra=0.):
    """Seconds to the target from every cell with every mover standing at its given place."""
    free = terrain.free.copy()
    for m, row in zip(movers, rows):
        free &= ~terrain.covers(m, row, PAD)
    value = np.where(free & np.isfinite(target), target, INF).astype(np.float32)
    q, tick = np.pad(value, 1, constant_values=INF), CELL / speed
    step = np.where(free, (terrain.weight + extra) * tick, INF).astype(np.float32)
    while True:
        straight, diagonal = neighbours(q, q)
        new = np.minimum(value, np.minimum(straight, diagonal + .4142 * step) + step)
        if np.array_equal(new, q[1:-1, 1:-1]):
            return new
        q[1:-1, 1:-1] = new


class Teacher(MoveWaitPlanner):
    """Chooses a turn and move-or-wait ten times a second."""

    world = None  # (course, movers) of the flight under way, set by install()

    def __init__(self, local_map, envelope, settings, policy=None):
        self.course, self.movers = self.world
        self.recovery_enabled = False
        self.table = self.phases = self.terrain = self.gate = None
        self.run = self.trip = None
        PpoPlanner.__init__(self, local_map, envelope, settings, policy=object())

    def reset(self):
        """The worker calls this after every cancelled proposal; the trip itself goes on."""
        if getattr(self, "decisions", None) is None:
            super().reset()

    # -- where to go ---------------------------------------------------------------------------------------------

    def refresh(self, position, now):
        """A new table when a mover launches, a gate is reached, or the old one runs out."""
        phases = tuple(m.phase > 0 for m in self.movers)
        if self.gate is not None and not self.gate.phase:
            if self.run is None and self.staged[self.cell(position)]:
                self.run, self.table = position[0], None
            elif self.run is not None and (position[1] > self.gate_row() - .4 or abs(position[0] - self.run) > 1.5):
                self.run, self.table = None, None  # it did not launch: go back and try again
        if self.table is not None and phases == self.phases and (self.table.settled or now - self.table.began < 8.):
            return
        if self.terrain is None:
            self.terrain = Terrain(self.course, self.envelope, position[2])
        self.phases = phases
        x, y = self.terrain.x[:, None], self.terrain.y[None]
        gap = np.hypot(x - self.trip[0], y - self.trip[1])
        target = np.where(gap <= self.goal_radius - .1, gap / self.speed, np.inf)
        gate = self.next_gate(position, target)
        if gate is not self.gate:
            self.gate, self.run = gate, None
        if gate is not None:
            target = self.gate_target(target)
        self.table = Table(self.terrain, self.speed, now, self.movers, target, self.trigger_zone())

    def next_gate(self, position, goal):
        """The truck to launch next: one that seals the way while it stands there. Flown at from the south it launches
        while there is still room to get clear. Any other truck is best never launched, so its trigger is flown round."""
        here = [m for m in self.movers if self.terrain.at_height(m)]
        self.after = settle(self.terrain, self.speed, here, [self.settled_at(m) for m in here], goal)
        trucks = sorted((m for m in here if not m.phase and m.spec["half_width"] > 0), key=lambda m: m.home[1])
        self.shunned = [m for m in trucks if self.reaches(position, settle(
            self.terrain, self.speed, here, [self.standing(k) if k is m else self.settled_at(k) for k in here], goal))]
        for m in trucks:
            if m not in self.shunned and position[1] < m.home[1] - m.spec["turn_radius"] - 2.6:
                return m
        ends = [path_of(m, 60.)[0][-1] for m in here]
        if trucks and not self.reaches(position, settle(self.terrain, self.speed, here, ends, goal)):
            for m in trucks:  # already past it: go back only if launching it is what opens the way
                rows = [parked(k)[0] if k is m else row for k, row in zip(here, ends)]
                if self.reaches(position, settle(self.terrain, self.speed, here, rows, goal)):
                    return m
        return None

    @staticmethod
    def standing(mover):
        return (*mover.centre[:2], mover.yaw, 0.)

    @staticmethod
    def settled_at(mover):
        return path_of(mover, 60.)[0][-1] if mover.phase else parked(mover)[0]

    def reaches(self, position, cost):
        i, j = self.cell(position)
        return np.isfinite(cost[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2]).any()

    def lane(self):
        """Where flying north launches the gate's mover, clear of the ground it swings over first."""
        s = self.gate.spec
        start = self.gate.home[0]
        if s["reverse_range"]:
            return start - s["reverse_range"], start + s["travel"][0]
        return start + s["turn_radius"] + 1., start + s["travel"][0] + s["half_width"] - .7

    def gate_row(self, end=False):
        """The staging row, or the end of the run north from it."""
        s = self.gate.spec
        row = self.gate.home[1] - s["turn_radius"]
        return row - (2.6 if end or self.run is not None else min(max(.8 * WARNING * self.speed + 2., 5.), 11.))

    def gate_target(self, goal):
        """A staging point south of the truck's lane, then a run north from it."""
        x, y, row = self.terrain.x[:, None], self.terrain.y[None], self.gate_row()
        if self.run is None:
            low, high = self.lane()
            north = (y > row - .5) & (y < self.gate_row(True))
            free = self.terrain.free & ~self.terrain.covers(self.gate, (*self.gate.home[:2], 0., 0.), PAD)
            open_column = (free | ~north).all(1)[:, None]  # nothing to fly round on the run, the truck included
            line = (x > low) & (x < high) & (np.abs(y - row) < CELL)
            line = line & open_column if (line & open_column & self.terrain.free).any() else line
            self.staged = (np.abs(y - row) < .4) & line.any(1)[:, None]
        else:
            line = (np.abs(x - self.run) < .4) & (np.abs(y - row) < CELL)
        far = self.after[np.isfinite(self.after)].max()
        return np.where(line, np.where(np.isfinite(self.after), self.after, far), np.inf)

    def trigger_zone(self):
        """Extra cost of flying where a truck could launch, other than straight north on the run at the gate's."""
        x, y = self.terrain.x[:, None], self.terrain.y[None]
        self.shun = np.zeros(self.terrain.free.shape, bool)
        for m in self.shunned:
            s, lane, half = m.spec, m.home[1] - m.spec["turn_radius"], m.spec["half_width"] + .3
            self.shun |= ((y > lane - LONGEST * self.speed) & (y < lane + .2)
                          & (x > m.home[0] - s["reverse_range"] - half) & (x < m.home[0] + s["travel"][0] + half))
        if self.gate is None:
            return 4. * self.shun
        s = self.gate.spec
        lane = self.gate.home[1] - s["turn_radius"]
        aside = y > self.gate_row() + .5 if self.run is None else np.abs(x - self.run) > .6
        return 4. * (self.shun | ((y > lane - LONGEST * self.speed) & (y < lane) & aside))

    def cell(self, position):
        i, j = int((position[0] - REGION[0]) / CELL), int((position[1] - REGION[2]) / CELL)
        return min(max(i, 0), len(self.terrain.x) - 1), min(max(j, 0), len(self.terrain.y) - 1)

    # -- how to fly there ----------------------------------------------------------------------------------------

    def search(self, start, now):
        """The cheapest manoeuvre of the next seconds, as one (turn, move) per decision.

        A beam over whole decisions, flown exactly as the controller flies them: turn, then a straight piece.
        """
        table, terrain, speed, dt = self.table, self.terrain, self.speed, self.period
        settled = table.settled and now >= table.began + (len(table.q) - 3) * table.tick
        lane = trigger = None
        if self.gate is not None:
            lane = self.gate.home[1] - self.gate.spec["turn_radius"]
            trigger = lane - LONGEST * speed
            if self.run is None:
                trigger = max(trigger, self.gate_row() + .5)
        x, y, h = np.array([start[0]]), np.array([start[1]]), np.array([self.heading])
        g, moved = np.zeros(1), np.array([bool(self.last_move)])
        history, over, best = [], None, math.inf
        for step in range(DEPTH):
            n, m = len(x), len(ACTIONS)
            parent = np.repeat(np.arange(n), m)
            turn, move = np.tile(ACTIONS[:, 0], n), np.tile(ACTIONS[:, 1] > 0, n)
            X, Y, H, G = x[parent], y[parent], h[parent], g[parent]
            G = G + np.where(moved[parent] & ~move, .1, 0.) + .01 * np.abs(turn)
            alive = np.ones(len(parent), bool)
            for k in range(HOLD):
                H = H - turn * MAX_TURN_RATE * dt
                c, s = np.cos(H), np.sin(H)
                pieces = np.linspace(0., self.segment, 4)  # the controller approves whole pieces
                alive &= ~move | terrain.swept(X[:, None] + pieces * c[:, None], Y[:, None] + pieces * s[:, None]).all(1)
                X, Y = X + c * speed * dt * move, Y + s * speed * dt * move
                when = now + (step * HOLD + k + 1) * dt - table.began
                rate = np.where(move, 1., 1. + (1. if settled else LINGER))
                for q, mover in enumerate(table.movers):
                    row = table.row(q, when)
                    alive &= ~touching(mover, row, X, Y, self.envelope, -.1 if row[3] else STANDING)
                    rate = rate + 12. * touching(mover, row, X, Y, self.envelope, PAD + .1 * row[3])
                if lane is not None:  # flying north anywhere but on the run launches the truck from too close
                    aside = True if self.run is None else np.abs(X - self.run) > .6
                    rate = rate + 4. * (move & (Y < lane) & (Y > trigger) & (s > .02) & aside)
                if self.shun.any():
                    i = np.clip(((X - REGION[0]) / CELL).astype(int), 0, len(terrain.x) - 1)
                    j = np.clip(((Y - REGION[2]) / CELL).astype(int), 0, len(terrain.y) - 1)
                    rate = rate + 4. * self.shun[i, j]
                G = G + rate * dt
            togo = table.cost(X, Y, now + (step + 1) * HOLD * dt)
            total = np.where(alive, G + np.where(np.isfinite(togo), togo, 500.), np.inf)
            order = np.argsort(total, kind="stable")
            order = order[np.isfinite(total[order])]
            if not len(order):
                break
            key = (np.round(X[order] / .12).astype(np.int64) * 4000003 + np.round(Y[order] / .12).astype(np.int64)) * 64 \
                + np.round(np.mod(H[order], 2 * math.pi) / math.radians(12.)).astype(np.int64) * 2 + move[order]
            keep = order[np.sort(np.unique(key, return_index=True)[1])[:WIDTH]]
            history.append((parent[keep], turn[keep], move[keep]))
            x, y, h, g, moved = X[keep], Y[keep], H[keep], G[keep], move[keep]
            i = np.clip(((x - REGION[0]) / CELL).astype(int), 0, len(terrain.x) - 1)
            j = np.clip(((y - REGION[2]) / CELL).astype(int), 0, len(terrain.y) - 1)
            reached = g + table.target[i, j]  # passing through the target counts, not only stopping in it
            if reached.min() < best:
                best, over, length = reached.min(), int(reached.argmin()), len(history)
        if not history:
            return [(0., False)]
        togo = onward(table, x, y, h, now + len(history) * HOLD * dt)
        total = g + np.where(np.isfinite(togo), togo, 500.)
        if best <= total.min() + .5:
            history = history[:length]
        else:
            over = int(np.argmin(total))
        actions = []
        for parent, turn, move in reversed(history):
            actions = [(float(turn[over]), bool(move[over]))] * HOLD + actions
            over = parent[over]
        return actions

    def plan(self, start, destination, now, evidence, *, physical=None):
        physical = start if physical is None else physical
        if self.trip != destination:
            self.trip, self.table, self.gate, self.run = destination, None, None, None
            self.heading = math.atan2(destination[1] - start[1], destination[0] - start[0])
            self.last_turn, self.last_move, self.last_decision = 0., 0, None
            self.actions, self.expected, self.planned = [], None, None
        current = self.map.current
        clearance = ObservedClearance(SimpleNamespace(settings=self.map.settings, bounds=current.bounds),
                                      self.envelope, current)
        near = math.dist(start[:2], destination[:2]) <= self.goal_radius
        if near and clearance.sweep_free(start, (destination[0], destination[1], start[2])):
            self.intentional_wait, self.last_move = False, 1
            return PlanResult("READY", "ppo_final_approach", (start, (destination[0], destination[1], start[2])))
        if self.anchor is None or math.dist(physical, self.anchor) > .5:
            self.anchor, self.anchor_time = physical, now
        if now - self.anchor_time > STUCK:
            return PlanResult("FAILED", "teacher_stuck")
        if self.decision_due(now):
            self.refresh(start, now)
            fresh = self.table is not self.planned
            drift = math.inf if self.expected is None else math.dist(start[:2], self.expected)
            if fresh or not self.actions or drift > .15 or now - self.searched > COMMIT:
                arrival = now + math.dist(start, physical) / self.speed  # `start` is the tip of the queue
                self.actions, self.planned, self.searched = self.search(start, arrival), self.table, now
            turn, move = self.actions.pop(0)
            heading = wrap(self.heading - turn * MAX_TURN_RATE * self.period)
            if move and not clearance.sweep_free(start, self.ahead(start, heading)):
                turn, move, heading, self.actions = 0., False, self.heading, []  # seen closer up, it is not free
            step = self.speed * self.period * move
            self.expected = start[0] + step * math.cos(heading), start[1] + step * math.sin(heading)
            self.heading, self.last_turn, self.last_move = heading, turn, int(move)
            self.intentional_wait = not move
            self.last_decision = now
            self.decisions += 1
        if self.intentional_wait:
            return PlanResult("HOLD", "ppo_wait")
        return PlanResult("READY", "ppo_step", (start, self.ahead(start, self.heading)))

    def ahead(self, start, heading):
        return (start[0] + self.segment * math.cos(heading), start[1] + self.segment * math.sin(heading), start[2])


def install(course, movers):
    """Let the controller's next flight in this process be flown by the teacher."""
    Teacher.world = (course, movers)
    planning_worker.MoveWaitPlanner = Teacher


def uninstall():
    planning_worker.MoveWaitPlanner = MoveWaitPlanner
