#!/usr/bin/env python3
"""Reproduce the NEREUS RT engineering campaigns from a configured build."""

import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import subprocess
import sys

import live


ROOT = Path(__file__).resolve().parents[1]


def binary(build, name):
    return str(build / (name + (".exe" if os.name == "nt" else "")))


def capture(command, directory, name):
    with (directory / f"{name}.txt").open("wb") as file:
        return subprocess.run(command, cwd=ROOT, stdout=file, stderr=subprocess.STDOUT).returncode


def numerical(build, output, seed, count, jobs):
    exe = binary(build, "nereus_validation_numerical")
    bounds = [(count * j // jobs, count * (j + 1) // jobs) for j in range(jobs)]
    with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
        def run(bound):
            start, end = bound
            return subprocess.run([exe, str(seed), str(end - start), str(start)],
                                  cwd=ROOT, capture_output=True)

        with (output / "numerical.jsonl").open("wb") as records, \
                (output / "numerical.stderr.txt").open("wb") as stderr:
            failed = False
            for result in pool.map(run, bounds):
                records.write(result.stdout)
                stderr.write(result.stderr)
                failed |= result.returncode != 0
    return int(failed)


def live_campaign(args, profile):
    if not args.url:
        raise ValueError(f"{profile} requires --url for the isolated validation supervisor")
    with (args.out / f"{profile}.jsonl").open("w", encoding="utf-8") as file:
        observer = live.Observation(args.url, file)
        if profile == "qnx":
            platform = observer.request("/api/state")
            if not platform["genuine_qnx"]:
                raise ValueError("the live server did not identify itself as QNX")
            observer.record(event="provenance", runtime=platform["runtime_platform"])
            results = live.scale(observer, args.seconds or 15)
        elif profile == "fault":
            results = live.faults(observer)
            if args.ssh_target:
                results += live.qnx_worker_faults(observer, args.ssh_target, args.ssh_key)
        else:
            results = live.endurance(observer, args.seconds or 600, args.poll)
    (args.out / f"{profile}-summary.json").write_text(json.dumps(results, indent=2) + "\n",
                                                       encoding="utf-8")
    return int(not all(row["pass_"] for row in results))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=["quick", "standard", "extensive", "qnx", "fault",
                                            "differential", "mutation", "endurance", "complete"])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--build", type=Path, default=Path("build/windows-release" if os.name == "nt"
                                                          else "build/linux-release"))
    parser.add_argument("--seed", type=int, default=20261210)
    parser.add_argument("--count", type=int, default=1_000_000)
    parser.add_argument("--jobs", type=int, default=8)
    parser.add_argument("--ticks", type=int, default=12)
    parser.add_argument("--seconds", type=float)
    parser.add_argument("--poll", type=float, default=5)
    parser.add_argument("--url", help="explicit base URL of the isolated development supervisor")
    parser.add_argument("--ssh-target", help="optional QNX SSH target for supervised worker faults")
    parser.add_argument("--ssh-key", type=Path)
    args = parser.parse_args()
    if (args.count < 1 or not 1 <= args.jobs <= 128 or args.ticks < 4 or
            args.seed < 0 or args.seed >= 2 ** 64 or
            args.poll <= 0 or (args.seconds is not None and args.seconds <= 0)):
        parser.error("positive count, jobs and times and a uint64 seed are required")
    args.out = args.out.resolve()
    args.build = args.build.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    status = {}
    profile = args.profile
    try:
        if profile in ("quick", "standard", "extensive", "complete"):
            command = ["ctest", "--test-dir", str(args.build), "--output-on-failure"]
            if profile == "quick":
                command += ["-R", "^(unit_core_math|parity_.*|validation_.*_smoke)$"]
            status["ctest"] = capture(command, args.out, "ctest")
        if profile in ("extensive", "differential", "complete"):
            status["numerical"] = numerical(args.build, args.out, args.seed, args.count,
                                            min(args.jobs, args.count))
        if profile in ("extensive", "complete"):
            status["replay"] = capture(
                [binary(args.build, "nereus_validation_replay"), str(args.seed), str(args.count),
                 str(args.jobs), str(args.ticks)], args.out, "replay")
            status["safety_model"] = capture(
                [sys.executable, str(ROOT / "validation/safety_model.py"), "--depth", "3", "6", "12", "24",
                 "--out", str(args.out / "safety-model.json"),
                 "--guard-tests-out", str(args.out / "safety-model-guard-tests.json")],
                args.out, "safety-model")
        if profile in ("mutation", "complete"):
            import mutate
            status["mutation"] = mutate.run(ROOT, args.out)
        if profile in ("qnx", "fault", "endurance"):
            status[profile] = live_campaign(args, profile)
        if profile == "complete":
            for campaign in ("qnx", "fault", "endurance"):
                status[campaign] = live_campaign(args, campaign)
    except (OSError, ValueError, RuntimeError) as error:
        print(error, file=sys.stderr)
        status["runner_error"] = str(error)
    finally:
        (args.out / "status.json").write_text(json.dumps(status, indent=2) + "\n", encoding="utf-8")
    return int(not status or any(status.values()))


if __name__ == "__main__":
    sys.exit(main())
