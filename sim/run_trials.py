# run_trials.py
# Monte Carlo runs of the follower in sim/world.py. Each trial: the person
# moves through a random scenario and then stops; after they stop the robot
# gets SETTLE_S seconds, then the final gap (robot front -> person) is recorded.
#
# usage: python3 -m sim.run_trials [--trials 50] [--seed 1]
# writes sim/results.csv and sim/RESULTS.md
import argparse
import csv
import math
import os
import random
import statistics

from sim.world import World, Person

SETTLE_S = 4.0
T_MAX = 60.0
TARGET_CM = 15.24          # 6 in
HERE = os.path.dirname(os.path.abspath(__file__))


def scenario(name, rng):
    """Return (Person, segments total time) for a named scenario."""
    if name == "stand":
        d = rng.uniform(0.5, 3.0)
        b = math.radians(rng.uniform(-25, 25))
        return Person(d * math.cos(b), d * math.sin(b), 0.0, [])
    if name == "walk_stop":
        d = rng.uniform(1.0, 2.5)
        b = math.radians(rng.uniform(-15, 15))
        h = math.radians(rng.uniform(-30, 30))
        return Person(d * math.cos(b), d * math.sin(b), h,
                      [(rng.uniform(2, 4), rng.uniform(0.3, 0.5), 0.0)])
    if name == "curve":
        d = rng.uniform(1.0, 2.0)
        return Person(d, 0.0, 0.0,
                      [(rng.uniform(3, 5), rng.uniform(0.3, 0.45),
                        rng.choice([-1, 1]) * rng.uniform(0.15, 0.35))])
    if name == "stop_and_go":
        d = rng.uniform(1.0, 2.0)
        v = rng.uniform(0.3, 0.45)
        return Person(d, 0.0, 0.0, [(2.0, v, 0.0), (2.0, 0.0, 0.0), (2.0, v, 0.0)])
    if name == "side_start":
        d = rng.uniform(1.0, 2.5)
        b = math.radians(rng.choice([-1, 1]) * rng.uniform(50, 150))
        return Person(d * math.cos(b), d * math.sin(b), 0.0, [])
    raise ValueError(name)


SCENARIOS = ["stand", "walk_stop", "curve", "stop_and_go", "side_start"]


def run_trial(name, seed):
    rng = random.Random(seed)
    person = scenario(name, rng)
    world = World(person, rng)
    # run until the person is done moving and the robot has held STOP for
    # SETTLE_S, or give up at T_MAX (counts as a failure if not in STOP)
    held = 0.0
    while world.t < T_MAX:
        world.run(world.t + 0.1)
        if person.stopped_for_good and world.ctx.state.name == "STOP":
            held += 0.1
            if held >= SETTLE_S:
                break
        else:
            held = 0.0
    gap, _, bearing = world.gap_and_bearing()
    stopped_at = next((t for t, s, _ in reversed(world.log) if s != "STOP"), 0.0)
    return dict(scenario=name, seed=seed,
                final_gap_cm=round(gap * 100, 2),
                min_gap_cm=round(world.min_gap * 100, 2),
                bearing_deg=round(math.degrees(bearing), 1),
                final_state=world.ctx.state.name,
                last_non_stop_t=round(stopped_at, 2),
                sim_time_s=round(world.t, 1),
                gain_l=round(world.robot.gain_l, 3), gain_r=round(world.robot.gain_r, 3),
                ir_scale=round(world.ir_scale, 3))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trials", type=int, default=50)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--ir-spread", type=float, default=0.17,
                    help="IR unit error vs typical curve (0.17 = datasheet min/max, ~0.03 after calibrate_ir.py)")
    ap.add_argument("--stop-cm", type=float, default=None, help="override config.STOP_CM")
    ap.add_argument("--out", default="RESULTS.md")
    args = ap.parse_args()

    import sim.world as world_mod
    from robot import config
    world_mod.IR_UNIT_SPREAD = args.ir_spread
    if args.stop_cm is not None:
        config.STOP_CM = args.stop_cm

    rows = []
    for si, name in enumerate(SCENARIOS):
        for i in range(args.trials):
            rows.append(run_trial(name, args.seed * 100000 + si * 1000 + i))

    with open(os.path.join(HERE, args.out.replace(".md", ".csv").lower()), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    lines = ["# Simulated follow results",
             "",
             "**Simulated, not measured.** Produced by `python3 -m sim.run_trials "
             f"--trials {args.trials} --seed {args.seed} --ir-spread {args.ir_spread}"
             f"{'' if args.stop_cm is None else f' --stop-cm {args.stop_cm}'}` using the real controller and IR "
             "conversion code against modeled hardware (`sim/world.py`). Re-measure on the "
             "real robot with a tape measure before quoting any of this.",
             "",
             f"Settings: STOP_CM = {config.STOP_CM}, IR unit spread = +-{args.ir_spread * 100:.0f}%.",
             "",
             f"Target: stop within {TARGET_CM:.2f} cm (6 in) of the person. Gap = robot "
             "front bumper to person surface, measured after the person has been still "
             f"for {SETTLE_S:.0f} s.",
             "",
             "| scenario | trials | final gap mean +- sd (cm) | min / max (cm) | within 6 in | contact (min gap < 1 cm) | ended in STOP | mean time to settle (s) |",
             "|---|---|---|---|---|---|---|---|"]
    for name in SCENARIOS + ["all"]:
        rs = rows if name == "all" else [r for r in rows if r["scenario"] == name]
        g = [r["final_gap_cm"] for r in rs]
        within = sum(1 for r in rs if 0 < r["final_gap_cm"] <= TARGET_CM)
        contact = sum(1 for r in rs if r["min_gap_cm"] < 1.0)
        in_stop = sum(1 for r in rs if r["final_state"] == "STOP")
        lines.append(f"| {name} | {len(rs)} | {statistics.mean(g):.1f} +- {statistics.pstdev(g):.1f} "
                     f"| {min(g):.1f} / {max(g):.1f} | {within}/{len(rs)} | {contact}/{len(rs)} | {in_stop}/{len(rs)} "
                     f"| {statistics.mean(r['sim_time_s'] for r in rs):.1f} |")
    with open(os.path.join(HERE, args.out), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines[8:]))


if __name__ == "__main__":
    main()
