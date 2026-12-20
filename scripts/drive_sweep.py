#!/usr/bin/env python3
"""Run the full drivability sweep against built native_sim binaries.

    python3 scripts/drive_sweep.py [options] A_EXE [B_EXE [C_EXE]]

The positional paths are the zephyr.exe binaries built from tests/drive
with the CAR_PROTOCOL_TWIN_SLIDERS, CAR_PROTOCOL_JOYSTICK and
CAR_PROTOCOL_BUTTONS Kconfig choices, in that order (one path is enough
on a branch that only has variant A).

The matrix is variant x reaction_ms {150,250,400} x bt_delay_ms
{0,50,100,200,400} x p_drop {0,5} x four courses.  Every run is a fresh
process with its parameters after --testargs, so all model values are
run-time inputs.  With the default options the script also runs the
twelve trajectory runs (four courses x three variants at reaction 250,
Bluetooth 100 ms, drop 0) and writes both CSVs in the same column format
as the old Twister sweep.

Only the Python standard library is used; the process pool runs each
zephyr.exe concurrently.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

COURSES = ("straight", "turn90", "slalom", "uturn")
VARIANTS = ("A", "B", "C")
REACTIONS_MS = (150, 250, 400)
DELAYS_MS = (0, 50, 100, 200, 400)
P_DROPS = (0, 5)

# Held fixed for the whole matrix, matching the old Kconfig defaults.
BT_JITTER_MS = 0
THUMB_NOISE = 3
UPDATE_MS = 100
SEED = 1
MAX_TIME_MS = 50000

TRAJECTORY_POINT = {"reaction_ms": 250, "bt_delay_ms": 100, "p_drop": 0}

RESULT_HEADER = (
    "course,variant,reaction_ms,bt_delay_ms,bt_jitter_ms,p_drop_permille,"
    "thumb_noise,update_ms,seed,finished,wall_hits,lap_time_ms,"
    "mean_path_error_mm,max_path_error_mm,swapped_ms\n"
)
TRAJECTORY_HEADER = (
    "kind,course,variant,reaction_ms,bt_delay_ms,p_drop_permille,seed,t_ms,"
    "x_mm,y_mm,theta_mrad,left_duty_permille,right_duty_permille\n"
)

_RESULT_RE = re.compile(r"^(?:straight|turn90|slalom|uturn),[A-Z],")
_TRAJ_RE = re.compile(r"^traj,")
_DROP_RE = re.compile(r"finish command dropped by the depth-1")


def _run_job(job):
    """Run one zephyr.exe process and return its parsed output."""
    exe, variant, course, reaction_ms, bt_delay_ms, p_drop, trajectory = job
    testargs = [
        f"course={course}",
        f"reaction_ms={reaction_ms}",
        f"bt_delay_ms={bt_delay_ms}",
        f"bt_jitter_ms={BT_JITTER_MS}",
        f"p_drop={p_drop}",
        f"thumb_noise={THUMB_NOISE}",
        f"update_ms={UPDATE_MS}",
        f"seed={SEED}",
        f"max_time_ms={MAX_TIME_MS}",
        f"trajectory={1 if trajectory else 0}",
    ]
    command = [str(exe), "--testargs", *testargs]
    proc = subprocess.run(
        command,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        errors="replace",
        timeout=300,
    )
    if proc.returncode != 0:
        tail = "\n".join(proc.stdout.splitlines()[-20:])
        raise RuntimeError(
            f"zephyr.exe failed (rc={proc.returncode}) for {variant} {course} "
            f"reaction={reaction_ms} delay={bt_delay_ms} p_drop={p_drop} "
            f"trajectory={trajectory}:\n{tail}"
        )
    return variant, course, reaction_ms, bt_delay_ms, p_drop, trajectory, proc.stdout


def _result_line(stdout):
    lines = [line.strip() for line in stdout.splitlines() if _RESULT_RE.match(line)]
    return lines[0] if lines else None


def _trajectory_lines(stdout):
    return [line.strip() for line in stdout.splitlines() if _TRAJ_RE.match(line)]


def _make_tasks(exes, trajectories):
    tasks = []
    for variant, exe in exes:
        for course in COURSES:
            for reaction_ms in REACTIONS_MS:
                for bt_delay_ms in DELAYS_MS:
                    for p_drop in P_DROPS:
                        tasks.append(
                            (exe, variant, course, reaction_ms, bt_delay_ms, p_drop,
                             False)
                        )
    if trajectories:
        for variant, exe in exes:
            for course in COURSES:
                tasks.append(
                    (
                        exe,
                        variant,
                        course,
                        TRAJECTORY_POINT["reaction_ms"],
                        TRAJECTORY_POINT["bt_delay_ms"],
                        TRAJECTORY_POINT["p_drop"],
                        True,
                    )
                )
    return tasks


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("exes", nargs="+", type=Path, help="A_EXE [B_EXE [C_EXE]]")
    parser.add_argument(
        "--out-dir", type=Path, default=Path("drivability-results")
    )
    parser.add_argument(
        "--jobs",
        type=int,
        default=os.cpu_count() or 1,
        help="number of parallel zephyr.exe processes (default: CPU count)",
    )
    parser.add_argument(
        "--no-trajectories", action="store_true", help="skip the trajectory runs"
    )
    args = parser.parse_args(argv)

    if not 1 <= len(args.exes) <= len(VARIANTS):
        parser.error("give between one and three zephyr.exe paths (A, B, C)")
    for path in args.exes:
        if not path.is_file():
            parser.error(f"not a file: {path}")
    if args.jobs < 1:
        parser.error("--jobs must be at least 1")

    exes = list(zip(VARIANTS, args.exes))
    trajectories = not args.no_trajectories
    tasks = _make_tasks(exes, trajectories)
    matrix_tasks = sum(1 for task in tasks if not task[-1])
    traj_tasks = len(tasks) - matrix_tasks

    started = time.monotonic()
    result_lines = []
    trajectory_lines = []
    finish_queue_drops = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        for index, out in enumerate(pool.map(_run_job, tasks), start=1):
            variant, course, reaction_ms, bt_delay_ms, p_drop, trajectory, stdout = out
            if _DROP_RE.search(stdout):
                finish_queue_drops += 1
            if trajectory:
                lines = _trajectory_lines(stdout)
                if not lines:
                    raise SystemExit(
                        f"no trajectory lines for {variant} {course} "
                        f"reaction={reaction_ms} delay={bt_delay_ms}"
                    )
                trajectory_lines.extend(lines)
            else:
                line = _result_line(stdout)
                if line is None:
                    raise SystemExit(
                        f"no result CSV line for {variant} {course} "
                        f"reaction={reaction_ms} delay={bt_delay_ms} "
                        f"p_drop={p_drop}"
                    )
                result_lines.append(line)
            if index % 30 == 0 or index == len(tasks):
                print(f"{index}/{len(tasks)} runs", flush=True)

    if len(result_lines) != matrix_tasks:
        raise SystemExit(
            f"expected {matrix_tasks} result rows, got {len(result_lines)}"
        )

    args.out_dir.mkdir(parents=True, exist_ok=True)
    with open(args.out_dir / "drive-sweep.csv", "w", encoding="utf-8") as f:
        f.write(RESULT_HEADER)
        for line in result_lines:
            f.write(line + "\n")
    if trajectories:
        with open(
            args.out_dir / "drive-trajectories.csv", "w", encoding="utf-8"
        ) as f:
            f.write(TRAJECTORY_HEADER)
            for line in trajectory_lines:
                f.write(line + "\n")

    elapsed = time.monotonic() - started
    print(
        f"wrote {len(result_lines)} matrix rows and {traj_tasks} trajectory runs "
        f"to {args.out_dir} in {elapsed:.1f} s",
        flush=True,
    )
    print(
        f"finish-code drops from the one-deep coordMsg queue: {finish_queue_drops}",
        flush=True,
    )


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(130)
