"""Exercise bounded estimator suspension on an isolated Linux supervisor."""

import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from phase2_pipeline import ROOT, executable, request, supervisor
from phase3_timing_attribution import attribute


def run(args):
    args.profile = "timing"
    args.stage_trace = True
    name = f"attrib_{os.getpid()}"
    with supervisor(args, name) as (port, env):
        state = request(port, "/api/state")
        pid = next(p["pid"] for p in state["processes"] if p["name"].removeprefix("nereus_") == "estimator")
        lines = Path(f"/proc/{pid}/status").read_text().splitlines()
        if f'PPid:\t{state["supervisor_pid"]}' not in lines:
            raise RuntimeError("estimator has another supervisor")
        trace = args.out / "timing.csv"
        with trace.open("wb") as file, subprocess.Popen(
                [executable(args.build, "nereus_validation_timing"), str(args.seconds)],
                stdout=file, env=env, cwd=ROOT) as capture:
            intervals = []
            origin = time.monotonic()
            for offset in (5, 11, 17):
                time.sleep(max(0, origin + offset - time.monotonic()))
                os.kill(pid, signal.SIGSTOP)
                begin = time.monotonic_ns()
                try:
                    time.sleep(.140)
                finally:
                    os.kill(pid, signal.SIGCONT)
                intervals.append([begin, time.monotonic_ns()])
            if capture.wait(timeout=args.seconds) != 0:
                raise RuntimeError("timing observer failed")
    report = attribute(trace, 100)
    report["estimator_pid"] = pid
    report["pause_intervals_monotonic_ns"] = intervals
    (args.out / "attribution.json").write_text(json.dumps(report, indent=2) + "\n")
    return bool(report["complete_matches"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--seconds", type=int, default=24)
    parser.add_argument("--targets", type=int, default=48)
    args = parser.parse_args()
    if not Path("/proc/self/status").exists() or not 19 <= args.seconds <= 180:
        parser.error("a Linux host and a 19–180 second capture are required")
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=False)
    return int(not run(args))


if __name__ == "__main__":
    raise SystemExit(main())
