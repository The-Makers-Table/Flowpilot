#!/usr/bin/env python3
"""
evaluate.py — Repeat simulated flights from varied starts and tabulate the results.

  python3 sim/evaluate.py --seeds 5 --jobs 4 --out results
"""

import argparse
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from queue import Queue

REPO = Path(__file__).resolve().parent.parent
WORLDS = ["room", "furnished", "corridor", "two_rooms"]


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--worlds", nargs="+", default=WORLDS)
    p.add_argument("--seeds", type=int, default=5)
    p.add_argument("--runtime", type=float, default=60)
    p.add_argument("--jobs", type=int, default=4, help="flights at once (about one CPU core each)")
    p.add_argument("--physics", choices=("builtin", "mujoco"), default="builtin")
    p.add_argument("--out", type=Path, default=Path("results"))
    args = p.parse_args()

    free = Queue()
    for i in range(args.jobs):
        free.put(i)

    def fly(job):
        world, seed = job
        inst, out = free.get(), args.out / f"{world}_{seed}"
        try:
            subprocess.run([sys.executable, REPO / "sim/run_sim.py", "--world", world, "--physics", args.physics,
                            "--seed", str(seed), "--runtime", str(args.runtime),
                            "--instance", str(inst), "--out", out],
                           stdout=subprocess.DEVNULL)
        finally:
            free.put(inst)
        return json.loads((out / "summary.json").read_text())

    jobs = [(w, s) for s in range(1, args.seeds + 1) for w in args.worlds]
    with ThreadPoolExecutor(args.jobs) as pool:
        runs = list(pool.map(fly, jobs))

    lines = ["| World | Flights without a crash | Reached the far end | Closest approach | Mean distance flown | Height error (RMS) |",
             "|---|---|---|---|---|---|"]
    for w in args.worlds:
        r = [x for x in runs if x["world"] == w]
        flown = [x for x in r if "distance_m" in x]
        if not flown:
            lines.append(f"| {w} | 0 / {len(r)} | - | - | - | - |")
            continue
        def mean(k):
            v = [x[k] for x in flown if x[k] is not None]
            return sum(v) / len(v) if v else float("nan")
        goals = [x["reached_far_end"] for x in flown if "reached_far_end" in x]
        far = f"{sum(goals)} / {len(r)}" if goals else "-"
        lines.append(f"| {w} | {sum(x['success'] for x in r)} / {len(r)} "
                     f"| {far} "
                     f"| {min(x['min_clearance_m'] for x in flown):.2f} m "
                     f"| {mean('distance_m'):.1f} m | {mean('height_rms_error_m') * 100:.0f} cm |")
    (args.out / "summary.md").write_text("\n".join(lines) + "\n")
    (args.out / "runs.json").write_text(json.dumps(runs, indent=1) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
