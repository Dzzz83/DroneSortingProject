"""Incremental fixed-height D* Lite on observed, full-envelope eight-neighbor edges.

Only the controller can authorize motion using fresh local occupancy.
"""
import heapq
import itertools
import math
import time
from typing import Optional, TypedDict

import numpy as np

from drone_sorting.mapping.clearance import ObservedClearance
from drone_sorting.mapping.grid_geometry import level_connector, neighbors, octile
from drone_sorting.mapping.local_planner import PlanResult, VehicleEnvelope, grid_result
from drone_sorting.mapping.occupancy import EvidenceGrid


class PlannerStats(TypedDict):
    expanded: int
    changed_edges: int
    synchronization_seconds: float
    repair_seconds: float
    reset_reason: Optional[str]


class DStarLite:
    allow_vertical = False
    axial_only = False

    def __init__(self, local_map, envelope, max_expansions=4000):
        if not isinstance(envelope, VehicleEnvelope):
            raise TypeError("Explicit VehicleEnvelope is required")
        if type(max_expansions) is not int or max_expansions <= 0:
            raise ValueError("max_expansions must be a positive integer")
        self.map = local_map
        self.envelope = envelope
        self.max_expansions = max_expansions
        self.cycle_active = False
        self.stats = PlannerStats(expanded=0, changed_edges=0, synchronization_seconds=0.,
                                          repair_seconds=0., reset_reason=None)
        self.reset('initialization')

    def reset(self, reason='explicit_reset'):
        self.g = {}
        self.rhs = {}
        self.queue = []
        self.queued = {}
        self.serial = itertools.count()
        self.edges = {}
        self.goal = None
        self.start = None
        self.altitude = 0.
        self.target_point = None
        self.key_offset = 0
        self.previous_evidence = None
        self.pending_reset_reason = reason

    def begin_cycle(self):
        """One budget for all local-goal candidates in an outer planning call."""
        self.cycle_active = True
        self.remaining = self.max_expansions
        self.stats = PlannerStats(expanded=0, changed_edges=0, synchronization_seconds=0.,
                                  repair_seconds=0., reset_reason=None)

    def end_cycle(self):
        self.cycle_active = False

    connector = staticmethod(level_connector)

    def _center(self, cell):
        r = self.map.settings.resolution
        return ((cell[0]+.5)*r, (cell[1]+.5)*r, self.altitude)

    def _key(self, cell):
        cost = min(self.g.get(cell, math.inf), self.rhs.get(cell, math.inf))
        # Different addition orders for equal diagonal paths must tie in the heap.
        priority = cost + octile(self.start, cell) + self.key_offset
        return (round(priority, 10), round(cost, 10))

    def _enqueue(self, cell):
        self.queued.pop(cell, None)
        if self.g.get(cell, math.inf) != self.rhs.get(cell, math.inf):
            entry = (*self._key(cell), next(self.serial), cell)
            self.queued[cell] = entry
            heapq.heappush(self.queue, entry)

    def _top(self):
        while self.queue and self.queued.get(self.queue[0][3]) != self.queue[0]:
            heapq.heappop(self.queue)
        return self.queue[0][:2] if self.queue else (math.inf, math.inf)

    def _edge(self, a, b):
        edge = tuple(sorted((a, b)))
        if edge not in self.edges:
            clear = self.clearance.sweep_free(self._center(a), self._center(b))
            self.edges[edge] = octile(a, b) if clear else math.inf
        return self.edges[edge]

    def _update_vertex(self, cell):
        if cell != self.goal:
            self.rhs[cell] = min(self._edge(cell, neighbor) + self.g.get(neighbor, math.inf)
                                 for neighbor in neighbors(cell))
        self._enqueue(cell)

    def _repair(self):
        expanded = 0
        while (self._top() < self._key(self.start)
               or self.rhs.get(self.start, math.inf) != self.g.get(self.start, math.inf)):
            if self.remaining == 0:
                return False, expanded
            if not self.queue:
                return True, expanded
            old_first, old_second, _serial, cell = heapq.heappop(self.queue)
            del self.queued[cell]
            self.remaining -= 1
            expanded += 1
            if (old_first, old_second) < self._key(cell):
                self._enqueue(cell)
            elif self.g.get(cell, math.inf) > self.rhs.get(cell, math.inf):
                self.g[cell] = self.rhs[cell]
                for neighbor in neighbors(cell):
                    self._update_vertex(neighbor)
            else:
                self.g[cell] = math.inf
                self._update_vertex(cell)
                for neighbor in neighbors(cell):
                    self._update_vertex(neighbor)
        return True, expanded

    def _grid(self, evidence):
        if isinstance(evidence, EvidenceGrid):
            return evidence
        shape = tuple(hi-lo+1 for lo, hi in self.map.bounds)
        states = np.zeros(shape, dtype=np.uint8)
        for cell, state in evidence.items():
            if all(lo <= value <= hi for value, (lo, hi) in zip(cell, self.map.bounds)):
                index = tuple(value-lo for value, (lo, _hi) in zip(cell, self.map.bounds))
                states[index] = 1 if state == 'free' else 2
        return EvidenceGrid(self.map.bounds, states, 0.)

    def _synchronize(self, evidence):
        """Diff complete remembered masks in world indices, not only the last window.

        A bounding box around changed voxels is conservative: it may recheck
        extra cached edges, but cannot miss an edge touched by the loaded box.
        """
        grid = self._grid(evidence)
        previous = self.previous_evidence
        self.previous_evidence = grid
        if previous is None:
            return
        bounds = tuple((min(a, c), max(b, d))
                       for (a, b), (c, d) in zip(previous.bounds, grid.bounds))
        shape = tuple(hi-lo+1 for lo, hi in bounds)
        changed = np.zeros(shape, dtype=np.bool_)
        for source in (previous, grid):
            slices = tuple(slice(lo-union_lo, hi-union_lo+1)
                           for (lo, hi), (union_lo, _union_hi) in zip(source.bounds, bounds))
            changed[slices] ^= source.free_mask
        if not np.any(changed):
            return
        # Reduce along each axis rather than allocating one triple per voxel.
        # Retained maps may contain millions of changed cells after a reset.
        lower_indices, upper_indices = [], []
        for axis in range(3):
            other_axes = tuple(i for i in range(3) if i != axis)
            occupied = np.flatnonzero(np.any(changed, axis=other_axes))
            lower_indices.append(int(occupied[0]) + bounds[axis][0])
            upper_indices.append(int(occupied[-1]) + bounds[axis][0] + 1)
        r = self.map.settings.resolution
        lower = np.array(lower_indices) * r
        upper = np.array(upper_indices) * r
        e = self.envelope
        touched = set()
        for (a, b), old_cost in list(self.edges.items()):
            start, end = self._center(a), self._center(b)
            limits = ((min(start[0], end[0])-e.half_x, max(start[0], end[0])+e.half_x),
                      (min(start[1], end[1])-e.half_y, max(start[1], end[1])+e.half_y),
                      (self.altitude-e.below, self.altitude+e.above))
            if any(hi < low or lo > high for (lo, hi), low, high in zip(limits, lower, upper)):
                continue
            cost = octile(a, b) if self.clearance.sweep_free(start, end) else math.inf
            if cost != old_cost:
                self.edges[(a, b)] = cost
                touched.update((a, b))
                self.stats['changed_edges'] += 1
        for cell in sorted(touched):
            self._update_vertex(cell)
        # Lazy deletion stays bounded even over long sequences of edge changes.
        if len(self.queue) > 2 * len(self.queued) + 64:
            self.queue = list(self.queued.values())
            heapq.heapify(self.queue)

    def plan(self, start, goal, now, evidence=None, clearance=None):
        own_cycle = not self.cycle_active
        if own_cycle:
            self.begin_cycle()
        try:
            return self._plan(tuple(start), tuple(goal), now, evidence, clearance)
        finally:
            if own_cycle:
                self.end_cycle()

    def _plan(self, start, goal, now, evidence, clearance):
        if (len(start) != 3 or len(goal) != 3
                or not all(math.isfinite(v) for v in (*start, *goal, now))):
            return PlanResult('HOLD', 'invalid_position_or_goal')
        if start[2] != goal[2]:
            return PlanResult('HOLD', 'altitude_change_not_supported')
        if self.map.bounds is None:
            return PlanResult('HOLD', 'empty_map')
        if evidence is None:
            evidence = {cell: state for cell, state, _age in self.map.snapshot(now)}
        if not evidence:
            return PlanResult('HOLD', 'no_current_map_evidence')
        self.clearance = clearance or ObservedClearance(self.map, self.envelope, evidence)
        if not self.clearance.volume_free(start):
            return PlanResult('HOLD', 'start_envelope_not_observed_free')
        if not self.clearance.volume_free(goal):
            return PlanResult('HOLD', 'goal_envelope_not_observed_free')
        origin = self.map.cell_at(start)[:2]
        destination = self.map.cell_at(goal)[:2]
        if self.target_point != goal or self.altitude != start[2]:
            reason = 'local_goal_or_altitude_changed' if self.goal is not None else self.pending_reset_reason
            self.reset()
            self.stats['reset_reason'] = reason
            self.goal, self.start, self.altitude = destination, origin, start[2]
            self.target_point = goal
            self.rhs[destination] = 0
            self._enqueue(destination)
        self.key_offset += octile(self.start, origin)
        self.start = origin
        started = time.perf_counter()
        self._synchronize(evidence)
        self.stats['synchronization_seconds'] += time.perf_counter()-started
        entry = self.connector(start, self._center(origin), self.clearance.sweep_free)
        exit_path = self.connector(self._center(destination), goal, self.clearance.sweep_free)
        if not entry or not exit_path:
            return PlanResult('HOLD', 'endpoint_connector_not_observed_free')
        started = time.perf_counter()
        complete, expanded = self._repair()
        self.stats['repair_seconds'] += time.perf_counter()-started
        self.stats['expanded'] += expanded
        if not complete:
            return PlanResult('HOLD', 'dstar_search_limit', expanded=expanded)
        if not math.isfinite(self.g.get(origin, math.inf)):
            return PlanResult('HOLD', 'no_observed_clear_route', expanded=expanded)
        cell = origin
        chain = [self._center(cell)]
        visited = {cell}
        while cell != destination:
            neighbor = min(neighbors(cell),
                           key=lambda n: (self._edge(cell, n) + self.g.get(n, math.inf), n))
            if (neighbor in visited or not math.isfinite(self._edge(cell, neighbor))
                    or self.g.get(neighbor, math.inf) >= self.g.get(cell, math.inf)):
                return PlanResult('HOLD', 'dstar_inconsistent_route', expanded=expanded)
            cell = neighbor
            visited.add(cell)
            chain.append(self._center(cell))
        return grid_result(entry, chain, exit_path, expanded, self.clearance.sweep_free)
