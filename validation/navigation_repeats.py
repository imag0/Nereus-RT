"""Repeat real-time and fixed-clock navigation fixtures, retaining failures."""

import argparse
import csv
import os
from pathlib import Path
import subprocess

from phase2_pipeline import executable, ROOT


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", required=True, type=Path)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--budget", type=float, help="run Phase 6 alone with a scaled planner time budget")
    args = parser.parse_args()
    if args.repeats < 1 or (args.budget is not None and not 0 < args.budget <= 1):
        parser.error("repeat count and budget must be positive, with budget no greater than one")
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=True)
    variants = {"wall": [] if args.budget is None else ["--phase6"],
                "deterministic": ["--phase6-deterministic"]}
    failures = 0
    with (output / "status.csv").open("w", newline="") as status:
        writer = csv.writer(status)
        writer.writerow(["mode", "repeat", "exit_code"])
        for index in range(1, args.repeats + 1):
            for mode, flags in variants.items():
                artifact = f"{mode}-{index}"
                env = dict(os.environ, NEREUS_RT_NAV_TRACE=str(output / (artifact + ".csv")))
                if args.budget is not None:
                    env["NEREUS_RT_NAV_BUDGET_SCALE"] = str(args.budget)
                with (output / (artifact + ".txt")).open("wb") as file:
                    test = subprocess.run([executable(args.build, "nereus_rt_colreg_tests"), *flags],
                                          env=env, cwd=ROOT, stdout=file, stderr=subprocess.STDOUT)
                writer.writerow([mode, index, test.returncode])
                status.flush()
                failures += test.returncode != 0
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
