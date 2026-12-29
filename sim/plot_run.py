#!/usr/bin/env python3
"""
plot_run.py — Draw the flown path of one or more runs on their floor plans.

  python3 sim/plot_run.py results/room_1 results/corridor_1 -o paths.png
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sim.world import WORLDS  # noqa: E402


def load(run):
    with open(run / "track.csv") as f:
        rows = [r for r in csv.DictReader(f) if float(r["t"]) >= 0]
    return np.array([[float(r[k]) for k in ("t", "x", "y", "clearance")] for r in rows])


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("runs", nargs="+", type=Path)
    p.add_argument("-o", "--out", default="paths.png")
    p.add_argument("--titles", nargs="+", help="one title per run")
    args = p.parse_args()
    fig, axes = plt.subplots(1, len(args.runs), figsize=(5 * len(args.runs), 4.6),
                             squeeze=False, layout="constrained")
    for i, (ax, run) in enumerate(zip(axes[0], args.runs)):
        info, a = json.loads((run / "summary.json").read_text()), load(run)
        title = args.titles[i] if args.titles else f"{info['world']} (simulation)"
        # x is north and y is east; plot north to the right so rooms read left to right
        for x1, y1, x2, y2 in WORLDS[info["world"]].segments:
            ax.plot([x1, x2], [y1, y2], color="#333", lw=3, solid_capstyle="round")
        ax.plot(a[:, 1], a[:, 2], color="#2563eb", lw=1.8)
        ax.plot(*a[0, 1:3], "o", color="#16a34a", ms=9, label="takeoff")
        ax.plot(*a[-1, 1:3], "s", color="#ea580c", ms=8, label="landing")
        near = a[:, 3].argmin()
        ax.plot(*a[near, 1:3], "x", color="#dc2626", ms=9, mew=2,
                label=f"closest approach {a[near, 3]:.2f} m")
        ax.set(title=title, xlabel="metres", aspect="equal")
        ax.invert_yaxis()
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncols=3,
                  frameon=False)
    fig.savefig(args.out, dpi=150, bbox_inches="tight")
    print(args.out)


if __name__ == "__main__":
    main()
