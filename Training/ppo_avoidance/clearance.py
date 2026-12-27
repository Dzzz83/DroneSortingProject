"""How close a PPO model flies to the course's turning truck, and how often ROS's supervisor has to step in.

  python Training/ppo_avoidance/clearance.py --models r9=MODEL.onnx r10=MODEL.onnx --random 330 12 --mission 331 4

The gap is the smallest horizontal distance between the loaded drone and that truck while the truck moves.
"""
import argparse
import logging
import math
from concurrent.futures import ProcessPoolExecutor

import numpy as np

import compare
import fly_course


def corners(centre, half, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [np.array((centre[0] + x * c - y * s, centre[1] + x * s + y * c)) for x, y in
            ((half[0], half[1]), (-half[0], half[1]), (-half[0], -half[1]), (half[0], -half[1]))]


def separation(a, b):
    """Distance between two rectangles that do not overlap."""
    def to_edge(p, q, r):
        d = r - q
        return float(np.linalg.norm(p - q - np.clip((p - q) @ d / (d @ d), 0., 1.) * d))
    return min(to_edge(p, y[i], y[(i + 1) % 4]) for x, y in ((a, b), (b, a)) for p in x for i in range(4))


def fly(job):
    name, model, condition, kind, start, goal, variation = job
    logging.disable(logging.CRITICAL)
    fly_course.install_fake_ros()
    course, gaps = fly_course.Course(fly_course.ROOT / "Training/results/course"), [math.inf]
    traffic = course.traffic if variation is None else fly_course.varied_traffic(course, variation)

    class Watched(fly_course.Mover):
        def advance(self, drone, dt):
            super().advance(drone, dt)
            if self.spec["turn_radius"] and self.velocity.any():
                body = corners(self.centre, self.half, self.yaw)
                gaps.append(0. if self.touches(drone) else min(
                    separation(corners(np.array(drone) + (lo + hi) / 2, (hi - lo) / 2, 0.), body) for lo, hi in self.PARTS))
    original, fly_course.Mover = fly_course.Mover, Watched
    try:
        speed, profile = condition.split(":")
        r = fly_course.fly(course, start, goal, "ppo", float(speed),
                           {**fly_course.planner_params("ppo", model), "~motion_profile": profile}, traffic=traffic)
    finally:
        fly_course.Mover = original
    return name, condition, kind, min(gaps), r["reasons"]["hazard_escape_stop"], bool(r["arrived"])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--models", nargs="+", required=True, metavar="NAME=FILE")
    parser.add_argument("--conditions", nargs="+", default=["1.2:constant", "1.4:constant", "2.0:dynamic"])
    parser.add_argument("--random", type=int, nargs=2, metavar=("SEED", "TRIPS"))
    parser.add_argument("--mission", type=int, nargs=2, metavar=("SEED", "TRIPS"))
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    trips = compare.trips(fly_course.Course(fly_course.ROOT / "Training/results/course"), args.random, args.mission)
    jobs = [(*m.split("=", 1), c, kind, start, goal, variation)
            for m in args.models for c in args.conditions for kind, _, start, goal, variation in trips]
    with ProcessPoolExecutor(args.workers) as pool:
        rows = list(pool.map(fly, jobs))
    for key in dict.fromkeys(r[:3] for r in rows):
        met = [r for r in rows if r[:3] == key and math.isfinite(r[3])]
        if not met:
            print(*key, "never met the truck")
            continue
        gaps = sorted(r[3] for r in met)
        print(*key, f"met {len(met)}, gap median {gaps[len(gaps) // 2]:.2f} m, least {gaps[0]:.2f} m, under 1 m "
              f"{sum(g < 1. for g in gaps)}, trips with a supervisor stop {sum(r[4] > 0 for r in met)}")


if __name__ == "__main__":
    main()
