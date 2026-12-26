"""Teach student.py's transformer to copy teacher.py, and a version of it without history.

  train_student.py record --round 0 --trips 600                                  # the teacher flies
  train_student.py train --rounds 0 --out Training/results/student/r0            # both versions, on the GPU
  train_student.py record --round 1 --trips 300 --model Training/results/student/r0_history   # it flies, teacher corrects
  train_student.py check --model Training/results/student/r0_history --seed 120 --trips 20 [--mission]

Offline only; needs Training/results/course.
"""
import argparse
import logging
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

import fly_course

FOLDER = fly_course.ROOT / "Training/results/student"
SPEEDS = (1.2, 1.4, 2.)
KEEP = ("vector", "masks", "velocities", "label", "action", "driver", "position", "heading", "goal", "now", "launched")
GRID = dict(channels=(32, 64, 64), width=192, layers=3, heads=6)


# -- flying and labelling --------------------------------------------------------------------------------------------

class Recorder:
    """Keeps what the student saw at each step and what the teacher would have done there."""

    def __init__(self, seed, teacher_flies):
        self.rng, self.teacher_flies = np.random.default_rng(seed), teacher_flies
        self.rows, self.teacher, self.burst, self.rescue = [], None, 0, -math.inf

    def attach(self, course, movers):
        self.course, self.movers = course, movers

    def label(self, planner, start, physical, destination, now):
        """The teacher's action here, or -1 if it knows no way on. It stays with its plan while the drone does."""
        import teacher
        from student import ACTIONS, HOLD
        t = self.teacher
        if t is None:
            teacher.Teacher.world = (self.course, self.movers)
            t = self.teacher = teacher.Teacher(planner.map, planner.envelope, dict(
                speed=planner.speed, decision_s=planner.period, segment_m=planner.segment,
                goal_radius_m=planner.goal_radius, stall_s=planner.stall_limit))
            t.trip, self.plan, self.planned, self.expected = destination, [], None, None
        t.heading, t.last_move = planner.heading, planner.last_move
        t.refresh(start, now)
        on_plan = self.expected is not None and math.dist(start[:2], self.expected[:2]) <= .15 \
            and abs(math.remainder(planner.heading - self.expected[2], 2 * math.pi)) < 1e-3
        if not self.plan or not on_plan or t.table is not self.planned or now - self.searched > teacher.COMMIT:
            self.plan = t.search(start, now + math.dist(start, physical) / t.speed)
            self.planned, self.searched = t.table, now
        if len(self.plan) < HOLD:  # nothing it could try survives
            self.plan, self.expected = [], None
            return -1
        turn, move = self.plan[0]
        self.plan = self.plan[HOLD:]
        x, y, h = start[0], start[1], planner.heading
        for _ in range(HOLD):
            h -= turn * teacher.MAX_TURN_RATE * planner.period
            x, y = x + move * planner.speed * planner.period * math.cos(h), y + move * planner.speed * planner.period * math.sin(h)
        self.expected = x, y, h
        return ACTIONS.index((turn, move))

    def stuck(self, now):
        """The student has gone nowhere for a while: let the teacher fly it out, so the rest of the trip is seen too."""
        for seconds, metres in ((8., 1.), (25., 5.)):
            n = round(seconds * 5)
            if len(self.rows) > n and now - self.rows[-n]["now"] < 2 * seconds:
                p = np.array([r["position"][:2] for r in self.rows[-n:]])
                if np.hypot(*(p - p[-1]).T).max() < metres:
                    return True
        return False

    def step(self, planner, view, choice, start, physical, destination, now):
        label = self.label(planner, start, physical, destination, now)
        if self.teacher_flies:
            action, driver = label, 0
            if self.burst == 0 and self.rng.random() < .03:
                self.burst, self.wrong = int(self.rng.integers(2, 7)), int(self.rng.integers(0, 6))
            if self.burst:
                self.burst, action, driver = self.burst - 1, self.wrong, 2
        else:
            action, driver = choice, 1
            if now > self.rescue and self.stuck(now):
                self.rescue = now + 6.
            if now <= self.rescue:
                action, driver = label, 0
        action = 6 if action < 0 else action
        self.rows.append(dict(view, label=label, action=action, driver=driver, position=start, heading=planner.heading,
                              goal=destination[:2], now=now, launched=[m.phase > 0 for m in self.movers]))
        return action


def yard_start(course, rng, area=(23., 54., 72., 117.)):
    """Anywhere between the warehouses, clear of the parked trucks and not already in the first one's way."""
    while True:
        x, y = rng.uniform(*area[:2]), rng.uniform(*area[2:])
        if 74. < y < 85.2 and 24. < x < 54.:
            continue
        a, b = int((x - 2.1) / .25) - course.origin[0], int((y - 2.1) / .25) - course.origin[1]
        if (course.cells[a:a + 18, b:b + 18, 7:17] != 2).all() and not any(
                t["lo"][0] - 2.1 < x < t["hi"][0] + 2.1 and t["lo"][1] - 2.1 < y < t["hi"][1] + 2.1 for t in course.traffic):
            return [round(float(x), 2), round(float(y), 2), 2.8]


def mission_start(rng):
    return [round(34. + rng.uniform(-.4, .4), 3), round(50. + rng.uniform(-.4, .4), 3), 2.8]


def ready():
    logging.disable(logging.CRITICAL)
    if "rospy" not in sys.modules:
        fly_course.install_fake_ros()
    import student
    return student


def record_one(job):
    seed, model = job
    student = ready()
    course, rng = fly_course.Course(FOLDER.parent / "course"), np.random.default_rng(seed)
    (start, goal), kind = fly_course.random_trips(course, 1, seed)[0], rng.random()
    if kind < .25:
        start, goal = mission_start(rng), [34., 143.5, 2.8]
    elif kind < .4:
        start = yard_start(course, rng)
    elif kind < .55:
        start = yard_start(course, rng, (40., 53., 100., 126.))  # round the second truck, where students got stuck
    speed = float(rng.choice(SPEEDS, p=(.35, .25, .4))) if rng.random() < .5 else float(rng.uniform(1.2, 2.))
    traffic = None if rng.random() < .3 else fly_course.varied_traffic(course, seed)
    recorder = student.StudentPlanner.recorder = Recorder(seed, model is None)
    try:
        r = fly_course.fly(course, start, goal, "student", speed, fly_course.planner_params("student", model),
                           limit=280. / speed, traffic=traffic)
    finally:
        student.StudentPlanner.recorder = None
    rows = recorder.rows
    return {k: np.array([row[k] for row in rows]) for k in KEEP}, dict(
        speed=speed, start=start, arrived=r["arrived"], terminal=str(r["terminal"]), seconds=r["seconds"],
        rescued=float(np.mean([row["driver"] == 0 for row in rows])))


def record(args):
    began, base = time.perf_counter(), (1000 + args.round) * 1000 + args.first
    jobs = [(base + i, None if args.model is None else args.model[i % len(args.model)]) for i in range(args.trips)]
    with ProcessPoolExecutor(args.workers) as pool:
        flown = [f for f in pool.map(record_one, jobs) if len(f[0]["label"])]
    FOLDER.mkdir(exist_ok=True)
    columns = {k: np.concatenate([f[0][k] for f in flown]) for k in KEEP}
    columns["vector"] = columns["vector"].astype(np.float16)
    np.savez(FOLDER / f"flights{args.round}_{args.first}.npz", length=[len(f[0]["label"]) for f in flown], **columns)
    ends = {}
    for _, f in flown:
        ends[f["terminal"]] = ends.get(f["terminal"], 0) + 1
    labels = columns["label"]
    print(f"round {args.round}: {len(flown)} trips, {len(labels)} steps in {time.perf_counter() - began:.0f} s | ends {ends} | "
          f"no label {np.mean(labels < 0):.1%} | teacher drives {np.mean(columns['driver'] == 0):.0%} | waits {np.mean(labels >= 5):.1%}"
          f" | actions {np.bincount(labels[labels >= 0], minlength=8) / max(1, (labels >= 0).sum())}".replace("\n", ""))
    agree = labels == columns["action"]
    print(f"  the driver did what the teacher would on {np.mean(agree[(labels >= 0) & (columns['driver'] == 1)]) if (columns['driver'] == 1).any() else math.nan:.0%} of the student's steps")


# -- training --------------------------------------------------------------------------------------------------------

def build(context, dropout=.1):
    import torch
    from torch import nn
    from student import CONTEXT, VECTOR
    width, heads = GRID["width"], GRID["heads"]

    class Block(nn.Module):
        def __init__(self):
            super().__init__()
            self.first, self.second = nn.LayerNorm(width), nn.LayerNorm(width)
            self.qkv, self.out = nn.Linear(width, 3 * width), nn.Linear(width, width)
            self.bias = nn.Parameter(torch.zeros(heads, CONTEXT))  # by how long ago
            self.feed = nn.Sequential(nn.Linear(width, 4 * width), nn.GELU(), nn.Linear(4 * width, width))
            self.drop = nn.Dropout(dropout)

        def forward(self, x, hidden, ago):
            b, n = x.shape[0], x.shape[1]
            q, k, v = self.qkv(self.first(x)).reshape(b, n, 3, heads, width // heads).permute(2, 0, 3, 1, 4).unbind(0)
            score = q @ k.transpose(2, 3) / math.sqrt(width // heads) + self.bias[:, ago][None]
            mixed = (score.masked_fill(hidden, -1e4).softmax(-1) @ v).transpose(1, 2).reshape(b, n, width)
            x = x + self.drop(self.out(mixed))
            return x + self.drop(self.feed(self.second(x)))

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            a, b, c = GRID["channels"]
            self.look = nn.Sequential(nn.Conv2d(4, a, 5, 2, 2), nn.GELU(), nn.Conv2d(a, b, 3, 2, 1), nn.GELU(),
                                      nn.Conv2d(b, c, 3, 2, 1), nn.GELU(), nn.Flatten(), nn.Linear(c * 36, width))
            self.read = nn.Sequential(nn.Linear(VECTOR, width), nn.GELU(), nn.Linear(width, width))
            self.blocks = nn.ModuleList(Block() for _ in range(GRID["layers"]))
            self.last, self.score = nn.LayerNorm(width), nn.Linear(width, 8)

        def step(self, image, vector):
            return self.look(image) + self.read(vector)

        def head(self, tokens, seen):
            """Scores for every step, each from itself and the `context` - 1 steps before it."""
            n = tokens.shape[1]
            at = torch.arange(n, device=tokens.device)
            ago = at[:, None] - at[None]
            outside = (ago < 0) | (ago >= context)
            hidden = outside[None, None] | ((seen[:, None, None] < .5) & (ago != 0)[None, None])
            for block in self.blocks:
                tokens = block(tokens, hidden, ago.clamp(0, CONTEXT - 1))
            return self.score(self.last(tokens))
    return Net()


def load(rounds):
    """Every recorded flight, on the GPU: about 1.3 kB a step."""
    import torch
    files = [f for r in rounds for f in sorted(FOLDER.glob(f"flights{r}_*.npz"))]
    parts, lengths = {k: [] for k in ("vector", "masks", "velocities", "label")}, []
    for f in files:
        with np.load(f) as z:
            lengths.append(z["length"])
            for k in parts:
                value = z[k]
                if k == "label" and int(f.name[7:].split("_")[0]) < 10:
                    # Flown with the first teacher, which went past truck 1 differently: keep what both agree on.
                    y = z["position"][:, 1]
                    value = np.where((y < 56.) | ((y > 92.) & z["launched"][:, 0]), value, -1)
                parts[k].append(torch.from_numpy(value).cuda())
    data = {k: torch.cat(v) for k, v in parts.items()}
    return data, np.concatenate(lengths), len(files)


def train(args):
    import torch
    import torch.nn.functional as F
    from student import CONTEXT
    torch.manual_seed(0)
    torch.backends.cudnn.benchmark = True
    data, lengths, files = load(args.rounds)
    first = np.concatenate(([0], np.cumsum(lengths)[:-1]))
    held = np.arange(len(lengths)) % 20 == 7  # for the printed agreement only; rounds are chosen by flying
    print(f"{files} files, {len(lengths)} trips, {lengths.sum()} steps, {float((data['label'] >= 0).float().mean()):.0%} labelled, {torch.cuda.memory_allocated() / 1e9:.1f} GB on the GPU")
    weights = torch.tensor([128, 64, 32, 16, 8, 4, 2, 1], device="cuda", dtype=torch.uint8)

    def batch(trips, starts):
        at = torch.as_tensor(first[trips] + starts, device="cuda")[:, None] + torch.arange(CONTEXT, device="cuda")
        seen = torch.arange(CONTEXT, device="cuda") < torch.as_tensor(lengths[trips] - starts, device="cuda")[:, None]
        at = torch.where(seen, at, at[:, :1])
        masks = data["masks"][at]
        bits = ((masks[..., None] & weights) != 0).reshape(*masks.shape[:-1], 48, 48).float()
        speed = torch.einsum("btgyx,btgc->btcyx", bits[:, :, 2:], data["velocities"][at]) / 2.5
        label = torch.where(seen, data["label"][at].long(), -1)
        return torch.cat((bits[:, :, :2], speed), 2), data["vector"][at].float(), seen.float(), label

    def scores(net, image, vector, seen):
        tokens = net.step(image.flatten(0, 1), vector.flatten(0, 1)).reshape(*seen.shape, -1)
        return net.head(tokens, seen)

    for name, context in (("history", CONTEXT), ("present", 1)):
        if args.only and name != args.only:
            continue
        rng, net = np.random.default_rng(1), build(context).cuda()
        if args.resume:
            net.load_state_dict(torch.load(f"{args.resume}_{name}.pt"))
        chance = np.where(held, 0., lengths) / lengths[~held].sum()
        decay = [p for p in net.parameters() if p.dim() > 1]
        rest = [p for p in net.parameters() if p.dim() <= 1]
        optimiser = torch.optim.AdamW([dict(params=decay, weight_decay=.02), dict(params=rest, weight_decay=0.)], lr=args.rate)
        schedule = torch.optim.lr_scheduler.OneCycleLR(optimiser, args.rate, args.steps, pct_start=.05)
        began, total = time.perf_counter(), 0.
        for step in range(1, args.steps + 1):
            trips = rng.choice(len(lengths), args.batch, p=chance)
            starts = np.floor(rng.random(args.batch) * (np.maximum(lengths[trips] - CONTEXT, 0) + 1)).astype(int)
            image, vector, seen, label = batch(trips, starts)
            with torch.autocast("cuda", torch.bfloat16):
                loss = F.cross_entropy(scores(net, image, vector, seen).float().flatten(0, 1), label.flatten(), ignore_index=-1)
            optimiser.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(net.parameters(), 1.)
            optimiser.step()
            schedule.step()
            if step % 100 == 0:
                total = float(loss)
            if step % (args.steps // 4) == 0:
                print(f"  {name} {step}: loss {total:.3f}, {step / (time.perf_counter() - began):.0f} steps/s", flush=True)
        net.eval()
        right, count = np.zeros(2), 0
        with torch.no_grad(), torch.autocast("cuda", torch.bfloat16):
            for trip in np.flatnonzero(held)[:200]:
                starts = np.arange(0, max(1, lengths[trip] - CONTEXT + 1), 32)
                image, vector, seen, label = batch(np.full(len(starts), trip), starts)
                out, known = scores(net, image, vector, seen), label >= 0
                right += [float((out.argmax(-1) == label)[known].sum()),
                          float(F.cross_entropy(out.float().flatten(0, 1), label.flatten(), ignore_index=-1, reduction="sum"))]
                count += int(known.sum())
        print(f"{name}: agrees with the teacher on {right[0] / count:.1%} of held-out steps, loss {right[1] / count:.3f}")
        torch.save(net.state_dict(), f"{args.out}_{name}.pt")
        export(net.float().cpu(), context, f"{args.out}_{name}")


def export(net, context, path):
    """Opset 14, so the ROS image's onnxruntime 1.9 can read it later."""
    import torch
    import warnings
    warnings.filterwarnings("ignore")
    from student import VECTOR

    class Step(torch.nn.Module):
        def forward(self, image, vector):
            return net.step(image, vector)

    class Head(torch.nn.Module):
        def forward(self, tokens, seen):
            return net.head(tokens, seen)[:, -1]
    net.requires_grad_(False)
    old = dict(opset_version=14, dynamo=False)
    torch.onnx.export(Step().eval(), (torch.zeros(1, 4, 48, 48), torch.zeros(1, VECTOR)), path + "_step.onnx",
                      input_names=["image", "vector"], output_names=["token"], **old)
    torch.onnx.export(Head().eval(), (torch.zeros(1, context, GRID["width"]), torch.ones(1, context)), path + "_head.onnx",
                      input_names=["tokens", "seen"], output_names=["scores"], **old)


# -- checking --------------------------------------------------------------------------------------------------------

def check_one(job):
    ready()
    return fly_course.fly_one(job)


def check(args):
    """Fly it by itself, on the same kind of trips as fly_course.py's sweeps."""
    course = fly_course.Course(FOLDER.parent / "course")
    if args.mission:
        rng = np.random.default_rng(args.seed)
        trips = [(mission_start(rng), [34., 143.5, 2.8]) for _ in range(args.trips)]
    else:
        trips = fly_course.random_trips(course, args.trips, args.seed)
    jobs = [("student", m, v, s, g, None if args.mission else args.seed * 1000 + i)
            for m in args.model for v in SPEEDS for i, (s, g) in enumerate(trips)]
    with ProcessPoolExecutor(args.workers) as pool:
        results = list(pool.map(check_one, jobs))
    for m in args.model:
        for v in SPEEDS:
            rows = [r for j, r in zip(jobs, results) if j[1:3] == (m, v)]
            hits = [r["contact"] for r in rows if r["contact"]]
            print(f"{Path(m).name:>14} {'mission' if args.mission else 'random'} seed {args.seed} {v} m/s: "
                  f"arrived {sum(r['arrived'] for r in rows)}/{len(rows)} | hit {len(hits)}")
            for r in rows if args.verbose else ():
                if not r["arrived"]:
                    print(f"{'':>16}{r['start'][:2]}: {r['terminal']} at ({r['end'][0]:.1f}, {r['end'][1]:.1f}) after "
                          f"{r['seconds']:.0f} s, launched {[n.split()[0] for n in r['launched']]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    p = commands.add_parser("record")
    p.add_argument("--round", type=int, required=True)
    p.add_argument("--first", type=int, default=0, help="number of the first trip, to add more to a round")
    p.add_argument("--trips", type=int, default=600)
    p.add_argument("--model", nargs="+", help="students that fly, in turn; without one the teacher flies")
    p = commands.add_parser("train")
    p.add_argument("--rounds", type=int, nargs="+", required=True, help="use these rounds' flights")
    p.add_argument("--out", required=True)
    p.add_argument("--resume")
    p.add_argument("--only", choices=("history", "present"))
    p.add_argument("--steps", type=int, default=4000)
    p.add_argument("--batch", type=int, default=64)
    p.add_argument("--rate", type=float, default=4e-4)
    p = commands.add_parser("check")
    p.add_argument("--model", nargs="+", required=True)
    p.add_argument("--seed", type=int, default=120)
    p.add_argument("--trips", type=int, default=20)
    p.add_argument("--mission", action="store_true")
    p.add_argument("--verbose", action="store_true")
    for p in (commands.choices["record"], commands.choices["check"]):
        p.add_argument("--workers", type=int, default=22)
    args = parser.parse_args()
    if args.command != "record":
        ready()  # student.py needs the stand-in ROS
    dict(record=record, train=train, check=check)[args.command](args)


if __name__ == "__main__":
    main()
