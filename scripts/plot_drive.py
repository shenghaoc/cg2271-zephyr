#!/usr/bin/env python3
"""Plot the drivability sweep produced by tests/drive on native_sim.

The result CSV is one line per run (tests/drive/src/test_drive.c); the
optional trajectory CSV is one line per 5 ms step (run with trajectory=1).
Only numpy and matplotlib are needed beyond the standard library.

    python3 scripts/plot_drive.py drive-sweep.csv \
        --trajectories drive-trajectories.csv \
        --traj-variant A --traj-reaction 250 --traj-delay 100 --traj-pdrop 0 \
        --out-dir plots
"""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402  (needs the Agg backend first)
from matplotlib.patches import Polygon  # noqa: E402

COURSE_NAMES = ("straight", "turn90", "slalom", "uturn")

RESULT_COLUMNS = [
    "course",
    "variant",
    "reaction_ms",
    "bt_delay_ms",
    "bt_jitter_ms",
    "p_drop_permille",
    "thumb_noise",
    "update_ms",
    "seed",
    "finished",
    "wall_hits",
    "lap_time_ms",
    "mean_path_error_mm",
    "max_path_error_mm",
    "swapped_ms",
]

TRAJECTORY_COLUMNS = [
    "kind",
    "course",
    "variant",
    "reaction_ms",
    "bt_delay_ms",
    "p_drop_permille",
    "seed",
    "t_ms",
    "x_mm",
    "y_mm",
    "theta_mrad",
    "left_duty_permille",
    "right_duty_permille",
]

VARIANT_NAMES = {
    "A": "A: twin sliders",
    "B": "B: self-centring joystick",
    "C": "C: discrete buttons",
}

# Mirrors tests/drive/src/drive_courses.c.  Only used to draw the maze around
# a trajectory; the simulation itself reads the C arrays.
COURSES = {
    "straight": {
        "walls": [
            ((-0.25, -0.40), (3.25, -0.40)),
            ((3.25, -0.40), (3.25, 0.40)),
            ((3.25, 0.40), (-0.25, 0.40)),
            ((-0.25, 0.40), (-0.25, -0.40)),
        ],
        "path": [
            (0.00, 0.00), (0.50, 0.00), (1.00, 0.00), (1.50, 0.00),
            (2.00, 0.00), (2.50, 0.00), (3.00, 0.00),
        ],
    },
    "turn90": {
        "walls": [
            ((-0.25, -0.40), (1.90, -0.40)),
            ((1.90, -0.40), (1.90, 2.00)),
            ((1.90, 2.00), (1.10, 2.00)),
            ((1.10, 2.00), (1.10, 0.40)),
            ((1.10, 0.40), (-0.25, 0.40)),
            ((-0.25, 0.40), (-0.25, -0.40)),
        ],
        "path": [
            (0.00, 0.00), (0.50, 0.00), (0.80, 0.00), (1.10, 0.00),
            (1.2035, 0.0136), (1.3000, 0.0536), (1.3828, 0.1172), (1.4464, 0.2000),
            (1.4864, 0.2964), (1.5000, 0.4000), (1.5000, 0.8000), (1.5000, 1.2000),
            (1.5000, 1.6000), (1.5000, 1.8500),
        ],
    },
    "slalom": {
        "walls": [
            ((-0.30, -0.95), (3.55, -0.95)),
            ((3.55, -0.95), (3.55, 0.95)),
            ((3.55, 0.95), (-0.30, 0.95)),
            ((-0.30, 0.95), (-0.30, -0.95)),
            ((0.775, 0.175), (0.925, 0.175)),
            ((0.925, 0.175), (0.925, 0.325)),
            ((0.925, 0.325), (0.775, 0.325)),
            ((0.775, 0.325), (0.775, 0.175)),
            ((1.575, -0.325), (1.725, -0.325)),
            ((1.725, -0.325), (1.725, -0.175)),
            ((1.725, -0.175), (1.575, -0.175)),
            ((1.575, -0.175), (1.575, -0.325)),
            ((2.375, 0.175), (2.525, 0.175)),
            ((2.525, 0.175), (2.525, 0.325)),
            ((2.525, 0.325), (2.375, 0.325)),
            ((2.375, 0.325), (2.375, 0.175)),
        ],
        "path": [
            (0.00, 0.00), (0.25, -0.05), (0.45, -0.30), (0.62, -0.48),
            (0.85, -0.52), (1.05, -0.48), (1.22, -0.30), (1.38, -0.05),
            (1.52, 0.25), (1.65, 0.52), (1.87, 0.48), (2.02, 0.27),
            (2.15, 0.00), (2.28, -0.28), (2.45, -0.52), (2.68, -0.50),
            (2.82, -0.46), (2.97, -0.33), (3.10, -0.16), (3.18, 0.02),
            (3.13, 0.22), (3.02, 0.40), (2.85, 0.54), (2.68, 0.60),
            (2.50, 0.62), (2.20, 0.62), (1.80, 0.62), (1.40, 0.62),
            (1.00, 0.62), (0.70, 0.60), (0.48, 0.48), (0.30, 0.30),
            (0.15, 0.12), (0.00, 0.00),
        ],
    },
    "uturn": {
        "walls": [
            ((-0.25, -0.85), (3.00, -0.85)),
            ((3.00, -0.85), (3.00, 0.85)),
            ((3.00, 0.85), (-0.25, 0.85)),
            ((-0.25, 0.85), (-0.25, -0.85)),
            ((1.35, -0.25), (1.95, -0.25)),
            ((1.95, -0.25), (1.95, 0.25)),
            ((1.95, 0.25), (1.35, 0.25)),
            ((1.35, 0.25), (1.35, -0.25)),
        ],
        "path": [
            (0.00, 0.00), (0.28, 0.04), (0.50, 0.24), (0.72, 0.46),
            (1.00, 0.55), (1.35, 0.55), (1.65, 0.55), (1.95, 0.55),
            (2.20, 0.55), (2.475, 0.476), (2.676, 0.275), (2.75, 0.00),
            (2.676, -0.275), (2.475, -0.476), (2.200, -0.55), (1.95, -0.55),
            (1.65, -0.55), (1.35, -0.55), (1.00, -0.55), (0.72, -0.46),
            (0.50, -0.24), (0.28, -0.04), (0.00, 0.00),
        ],
    },
}

# Assumptions from tests/drive/src/drive_assumptions.h, only for drawing
# footprint outlines on a trajectory plot.
CAR_LENGTH_M = 0.22
CAR_WIDTH_M = 0.16


def _parse_result_row(raw):
    try:
        if not raw or raw.get("course") not in COURSE_NAMES:
            return None
        return {
            "course": raw["course"],
            "variant": raw["variant"],
            "reaction_ms": int(raw["reaction_ms"]),
            "bt_delay_ms": int(raw["bt_delay_ms"]),
            "bt_jitter_ms": int(raw.get("bt_jitter_ms", 0)),
            "p_drop_permille": int(raw["p_drop_permille"]),
            "thumb_noise": int(raw.get("thumb_noise", 0)),
            "update_ms": int(raw.get("update_ms", 0)),
            "seed": int(raw.get("seed", 0)),
            "finished": raw["finished"].strip().lower() in ("yes", "true", "1"),
            "wall_hits": int(raw["wall_hits"]),
            "lap_time_ms": int(raw["lap_time_ms"]),
            "mean_path_error_mm": int(raw["mean_path_error_mm"]),
            "max_path_error_mm": int(raw["max_path_error_mm"]),
            "swapped_ms": int(raw["swapped_ms"]),
        }
    except (KeyError, ValueError):
        return None


def read_results(path):
    rows = []
    seen = set()
    with open(path, newline="", encoding="utf-8") as f:
        for raw in csv.DictReader(f):
            row = _parse_result_row(raw)
            if row is None:
                continue
            key = tuple(row[column] for column in RESULT_COLUMNS)
            if key in seen:
                continue
            seen.add(key)
            rows.append(row)
    if not rows:
        raise SystemExit(f"no drivability result rows in {path}")
    return rows


def _cells(rows):
    """Group rows by (variant, p_drop, reaction, delay) -> list of runs."""
    cells = defaultdict(list)
    for row in rows:
        cells[
            (
                row["variant"],
                row["p_drop_permille"],
                row["reaction_ms"],
                row["bt_delay_ms"],
            )
        ].append(row)
    return cells


def _metric(rows, name):
    if name == "finish":
        return sum(1 for row in rows if row["finished"]) / len(rows)
    return sum(row["wall_hits"] for row in rows) / len(rows)


def plot_sweep(rows, out_dir):
    cells = _cells(rows)
    variants = sorted({row["variant"] for row in rows})
    pdrops = sorted({row["p_drop_permille"] for row in rows})
    reactions = sorted({row["reaction_ms"] for row in rows})
    delays = sorted({row["bt_delay_ms"] for row in rows})

    for filename, metric, ylabel in (
        ("finish-rate.png", "finish", "Finish rate"),
        ("wall-hits.png", "hit", "Mean wall hits per run"),
    ):
        fig, axes = plt.subplots(
            len(variants),
            len(pdrops),
            figsize=(5.4 * len(pdrops), 3.8 * len(variants)),
            squeeze=False,
        )
        for i, variant in enumerate(variants):
            for j, pdrop in enumerate(pdrops):
                ax = axes[i][j]
                for reaction in reactions:
                    xs, ys = [], []
                    for delay in delays:
                        cell = cells.get((variant, pdrop, reaction, delay))
                        if not cell:
                            continue
                        xs.append(delay)
                        ys.append(_metric(cell, metric))
                    if xs:
                        ax.plot(xs, ys, marker="o", linewidth=1.5, label=f"{reaction} ms")
                ax.set_title(
                    f"{VARIANT_NAMES.get(variant, variant)}, p_drop {pdrop} per mille",
                    fontsize=10,
                )
                ax.set_xlabel("Bluetooth delay (ms)")
                ax.set_ylabel(ylabel)
                ax.set_xticks(delays)
                ax.set_ylim(-0.03, 1.05)
                ax.grid(True, alpha=0.3)
                ax.legend(title="reaction", fontsize=7, title_fontsize=7)
        fig.suptitle("Drivability sweep: " + ylabel.lower() + " vs Bluetooth delay", fontsize=12)
        fig.tight_layout()
        fig.savefig(out_dir / filename, dpi=150)
        plt.close(fig)


def print_summary(rows):
    cells = _cells(rows)
    variants = sorted({row["variant"] for row in rows})
    pdrops = sorted({row["p_drop_permille"] for row in rows})
    reactions = sorted({row["reaction_ms"] for row in rows})
    delays = sorted({row["bt_delay_ms"] for row in rows})
    print("variant p_drop reaction_ms: finish rate at delays " + " ".join(str(d) for d in delays))
    for variant in variants:
        for pdrop in pdrops:
            for reaction in reactions:
                rates = []
                for delay in delays:
                    cell = cells.get((variant, pdrop, reaction, delay))
                    rates.append("-" if not cell else f"{_metric(cell, 'finish'):.2f}")
                print(f"{variant} {pdrop} {reaction}: " + " ".join(rates))


def read_trajectories(path):
    groups = defaultdict(list)
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None or "kind" not in reader.fieldnames:
            raise SystemExit(f"{path}: expected a trajectory CSV with a 'kind' column")
        for raw in reader:
            if raw.get("kind") != "traj":
                continue
            try:
                row = {
                    "course": raw["course"],
                    "variant": raw["variant"],
                    "reaction_ms": int(raw["reaction_ms"]),
                    "bt_delay_ms": int(raw["bt_delay_ms"]),
                    "p_drop_permille": int(raw["p_drop_permille"]),
                    "seed": int(raw["seed"]),
                    "t_ms": int(raw["t_ms"]),
                    "x_mm": int(raw["x_mm"]),
                    "y_mm": int(raw["y_mm"]),
                    "theta_mrad": int(raw["theta_mrad"]),
                }
            except (KeyError, ValueError):
                continue
            groups[
                (
                    row["course"],
                    row["variant"],
                    row["reaction_ms"],
                    row["bt_delay_ms"],
                    row["p_drop_permille"],
                    row["seed"],
                )
            ].append(row)
    for rows in groups.values():
        rows.sort(key=lambda row: row["t_ms"])
    return groups


def _footprint(x, y, theta):
    c, s = math.cos(theta), math.sin(theta)
    hl, hw = CAR_LENGTH_M / 2.0, CAR_WIDTH_M / 2.0
    return [
        (x + c * hl - s * hw, y + s * hl + c * hw),
        (x + c * hl + s * hw, y + s * hl - c * hw),
        (x - c * hl + s * hw, y - s * hl - c * hw),
        (x - c * hl - s * hw, y - s * hl + c * hw),
    ]


def _select_trajectories(groups, args):
    selected = []
    for key in sorted(groups):
        course, variant, reaction, delay, pdrop, seed = key
        if args.traj_course and args.traj_course != "all" and course != args.traj_course:
            continue
        if args.traj_variant is not None and variant != args.traj_variant:
            continue
        if args.traj_reaction is not None and reaction != args.traj_reaction:
            continue
        if args.traj_delay is not None and delay != args.traj_delay:
            continue
        if args.traj_pdrop is not None and pdrop != args.traj_pdrop:
            continue
        if args.traj_seed is not None and seed != args.traj_seed:
            continue
        selected.append((key, groups[key]))
    return selected


def plot_trajectories(groups, args, out_dir):
    selected = _select_trajectories(groups, args)
    if not selected:
        print("no trajectory groups matched the filters")
        return
    cols = 2 if len(selected) > 1 else 1
    rows_n = math.ceil(len(selected) / cols)
    fig, axes = plt.subplots(rows_n, cols, figsize=(6.0 * cols, 5.4 * rows_n), squeeze=False)
    for n, (key, traj) in enumerate(selected):
        course, variant, reaction, delay, pdrop, seed = key
        ax = axes[n // cols][n % cols]
        geometry = COURSES.get(course)
        if geometry is not None:
            for wall in geometry["walls"]:
                ax.plot(
                    [wall[0][0], wall[1][0]],
                    [wall[0][1], wall[1][1]],
                    color="black",
                    linewidth=1.6,
                )
            path = np.asarray(geometry["path"], dtype=float)
            ax.plot(path[:, 0], path[:, 1], "--", color="0.65", linewidth=1.0)
        xs = np.asarray([row["x_mm"] for row in traj], dtype=float) / 1000.0
        ys = np.asarray([row["y_mm"] for row in traj], dtype=float) / 1000.0
        theta = np.asarray([row["theta_mrad"] for row in traj], dtype=float) / 1000.0
        ax.plot(xs, ys, color="#1f77b4", linewidth=1.5)
        step = max(1, len(traj) // 12)
        for idx in range(0, len(traj), step):
            ax.add_patch(
                Polygon(
                    _footprint(xs[idx], ys[idx], theta[idx]),
                    closed=True,
                    fill=False,
                    edgecolor="0.45",
                    linewidth=0.5,
                    alpha=0.7,
                )
            )
        ax.plot(xs[0], ys[0], "o", color="#2ca02c", markersize=5)
        ax.plot(xs[-1], ys[-1], "x", color="#d62728", markersize=7)
        ax.set_title(
            f"{course}: {VARIANT_NAMES.get(variant, variant)}, reaction {reaction} ms, "
            f"BT {delay} ms, p_drop {pdrop}/1000, seed {seed}",
            fontsize=9,
        )
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.25)
        ax.margins(0.08)
    for n in range(len(selected), rows_n * cols):
        axes[n // cols][n % cols].axis("off")
    fig.suptitle("Simulated trajectories (green dot = start, red cross = end)", fontsize=12)
    fig.tight_layout()
    fig.savefig(out_dir / "trajectories.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("csv_file", type=Path, help="result CSV (one line per run)")
    parser.add_argument(
        "--trajectories", type=Path, default=None, help="optional trajectory CSV"
    )
    parser.add_argument("--out-dir", type=Path, default=Path("drivability-results"))
    parser.add_argument("--traj-course", default=None, help="course name or 'all'")
    parser.add_argument("--traj-variant", default=None)
    parser.add_argument("--traj-reaction", type=int, default=None)
    parser.add_argument("--traj-delay", type=int, default=None)
    parser.add_argument("--traj-pdrop", type=int, default=None)
    parser.add_argument("--traj-seed", type=int, default=None)
    args = parser.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    rows = read_results(args.csv_file)
    plot_sweep(rows, args.out_dir)
    print_summary(rows)
    if args.trajectories is not None:
        groups = read_trajectories(args.trajectories)
        if groups:
            plot_trajectories(groups, args, args.out_dir)
        else:
            print(f"no trajectory rows in {args.trajectories}")
    print(f"wrote plots to {args.out_dir}")


if __name__ == "__main__":
    main()
