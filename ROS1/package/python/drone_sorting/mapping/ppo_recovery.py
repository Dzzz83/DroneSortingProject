"""Measured, simulation-time recovery history for shared_move_wait_v2.

Horizontal metres; heading radians increase clockwise about Unity +Y.
History contains decision samples only, never queued endpoints or route fields.
"""
import math

import numpy as np


class RecoveryMemory:
    def __init__(self):
        self.samples = []
        self.best = math.inf
        self.progress_time = None

    def record(self, position, heading, now, goal_distance):
        x, y = position[:2]
        if not all(math.isfinite(value) for value in (x, y, heading, now, goal_distance)):
            raise ValueError('Invalid recovery sample')
        if self.samples and now < self.samples[-1][0]:
            raise ValueError('Backward recovery time')
        if self.samples and now == self.samples[-1][0]:
            return
        if self.progress_time is None or goal_distance <= self.best - .5:
            self.best, self.progress_time = goal_distance, now
        turn = path = 0.
        if self.samples:
            previous = self.samples[-1]
            turn = previous[4] + math.atan2(math.sin(heading - previous[3]), math.cos(heading - previous[3]))
            path = previous[5] + math.hypot(x - previous[1], y - previous[2])
        self.samples.append((now, x, y, heading, turn, path))
        # Keep one boundary predecessor for irregular sampling.
        while len(self.samples) > 2 and self.samples[1][0] <= now - 30.:
            self.samples.pop(0)

    def window(self, seconds):
        if not self.samples:
            return []
        cutoff = self.samples[-1][0] - seconds
        recent = [sample for sample in self.samples if sample[0] >= cutoff]
        before = [sample for sample in self.samples if sample[0] < cutoff]
        if before and recent and recent[0][0] > cutoff:
            left, right = before[-1], recent[0]
            fraction = (cutoff - left[0]) / (right[0] - left[0])
            boundary = tuple(a + fraction * (b - a) for a, b in zip(left, right))
            recent.insert(0, boundary)
        return recent

    @staticmethod
    def returns(samples, position):
        """Count completed hysteretic departures and returns around this position."""
        anchored = away = False
        count = 0
        for sample in samples:
            distance = math.hypot(sample[1] - position[0], sample[2] - position[1])
            if distance <= .2:
                if anchored and away:
                    count += 1
                anchored, away = True, False
            elif anchored and distance > .4:
                away = True
        return count

    def features(self):
        if len(self.samples) < 2:
            return np.zeros(4, dtype=np.float32)
        current = self.samples[-1]
        recent = self.window(10.)
        first = recent[0]
        path = current[5] - first[5]
        efficiency = math.hypot(current[1] - first[1], current[2] - first[2]) / path if path >= .05 else 0.
        return np.asarray((min((current[0] - self.progress_time) / 30., 1.),
            min(self.returns(self.window(30.), current[1:3]) / 3., 1.),
            max(-1., min((current[4] - first[4]) / (4 * math.pi), 1.)),
            max(0., min(efficiency, 1.))), dtype=np.float32)

    @property
    def loop_window(self):
        recent = self.window(10.)
        if len(recent) < 2:
            return False
        first, current = recent[0], recent[-1]
        path = current[5] - first[5]
        return (current[0] - first[0] >= 10. - 1e-5 and path >= 1.
                and abs(current[4] - first[4]) >= 2 * math.pi - 1e-5
                and math.hypot(current[1] - first[1], current[2] - first[2]) / path <= .25
                and self.returns(recent, current[1:3]) > 0)
