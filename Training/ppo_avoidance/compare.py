"""Fly several PPO models over the same offline trips and compare arrivals and hits.

  python Training/ppo_avoidance/compare.py OUT.json --models r7=ROS1/package/models/ppo_traffic.onnx new=MODEL.onnx \\
    --random 300 20 --mission 301 10

Conditions are speed:profile. Trips run in one pool; OUT.json is rewritten as they finish, and a repeated call with
the same file flies only what is missing. fly_course.py explains the simulator and what it leaves out.
"""
import argparse
import json
import zlib
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

import numpy as np

import fly_course


def trips(course, random, mission):
    """(kind, number, start, goal, traffic variation), drawn as fly_course.py's sweeps draw them."""
    result = []
    if random:
        seed, count = random
        result += [("random", i, s, g, seed * 1000 + i) for i, (s, g) in
                   enumerate(fly_course.random_trips(course, count, seed))]
    if mission:
        seed, count = mission
        rng = np.random.default_rng(seed)
        result += [("mission", i, [round(34. + rng.uniform(-.4, .4), 3), round(50. + rng.uniform(-.4, .4), 3), 2.8],
                    [34., 143.5, 2.8], None) for i in range(count)]
    return result


def fly(key, job):
    r = fly_course.fly_one(job)
    return key, dict(arrived=bool(r["arrived"]), hit=r["contact"], terminal=str(r["terminal"]), seconds=round(r["seconds"], 1),
                     length=round(r["length"], 1), end=[round(float(v), 1) for v in r["end"]], launched=r["launched"])


def table(done, models, conditions):
    print(f"{'':>12} " + " ".join(f"{c + ' ' + k:>22}" for c in conditions for k in ("random", "mission")) + f"{'all':>14}")
    for m in models:
        cells, total = [], []
        for c in conditions:
            for kind in ("random", "mission"):
                rows = [r for k, r in done.items() if k.split("|")[:3] == [m, c, kind]]
                total += rows
                cells.append(f"{sum(r['arrived'] for r in rows)}/{len(rows)}, {sum(bool(r['hit']) for r in rows)} hit")
        print(f"{m:>12} " + " ".join(f"{c:>22}" for c in cells)
              + f"{sum(r['arrived'] for r in total):>5}/{len(total)}, {sum(bool(r['hit']) for r in total)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("out", type=Path)
    parser.add_argument("--models", nargs="+", required=True, metavar="NAME=FILE")
    parser.add_argument("--conditions", nargs="+", default=["1.2:constant", "1.4:constant", "2.0:constant", "2.0:dynamic"])
    parser.add_argument("--random", type=int, nargs=2, metavar=("SEED", "TRIPS"))
    parser.add_argument("--mission", type=int, nargs=2, metavar=("SEED", "TRIPS"))
    parser.add_argument("--workers", type=int, default=12)
    args = parser.parse_args()
    models = dict(m.split("=", 1) for m in args.models)
    done = json.loads(args.out.read_text()) if args.out.exists() else {}
    jobs = {}
    for kind, i, start, goal, variation in trips(fly_course.Course(fly_course.ROOT / "Training/results/course"),
                                                 args.random, args.mission):
        for condition in args.conditions:
            speed, profile = condition.split(":")
            for name, path in models.items():
                seed = (args.random if kind == "random" else args.mission)[0]
                # The file's checksum keeps a changed model from reusing old flights.
                key = "|".join((name, condition, kind, str(seed), str(i), "%08x" % zlib.crc32(Path(path).read_bytes())))
                if key not in done:
                    jobs[key] = ("ppo", path, float(speed), start, goal, variation, {"~motion_profile": profile})
    with ProcessPoolExecutor(args.workers) as pool:
        for n, future in enumerate(as_completed([pool.submit(fly, *job) for job in jobs.items()]), 1):
            key, row = future.result()
            done[key] = row
            if n % 20 == 0 or n == len(jobs):
                args.out.write_text(json.dumps(done, indent=0))
    table(done, models, args.conditions)


if __name__ == "__main__":
    main()
