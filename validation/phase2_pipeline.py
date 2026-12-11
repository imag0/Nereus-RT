"""Run reset and timing campaigns against a supervisor created for this invocation."""

import argparse
from contextlib import contextmanager
import csv
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import urllib.request
import uuid


ROOT = Path(__file__).resolve().parents[1]


def executable(build, name):
    return str(build.resolve() / (name + (".exe" if os.name == "nt" else "")))


def request(port, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=3) as response:
        return json.load(response)


def command(port, action, **fields):
    return request(port, "/api/fault", {"action": action, **fields})


@contextmanager
def supervisor(args, namespace, periodic=False):
    with socket.socket() as reservation:
        reservation.bind(("127.0.0.1", 0))
        port = reservation.getsockname()[1]
    env = dict(os.environ, NEREUS_RT_NS=namespace, NEREUS_RT_COLLISION_PERIODIC=str(int(periodic)))
    if args.profile == "reset":
        env["NEREUS_RT_EPOCH_TRACE"] = str(args.out / "predictor-epochs.csv")
    elif args.profile in ("diagnose", "fault") or args.stage_trace:
        env["NEREUS_RT_NEURAL_TRACE"] = str(args.out / f"{namespace}-neural.csv")
        env["NEREUS_RT_ESTIMATOR_TRACE"] = str(args.out / f"{namespace}-estimator.csv")
    duration = int(20 + (args.resets * (args.window + 1) if args.profile == "reset" else args.seconds + 60))
    with (args.out / f"{namespace}-supervisor.txt").open("wb") as file:
        proc = subprocess.Popen([executable(args.build, "nereus_supervisor"),
                                "--asset-root", str(ROOT), "--viz-dir", str(ROOT / "visualization"),
                                "--scenario", "port_approach", "--nav-mode", "route", "--targets", str(args.targets),
                                "--http-port", str(port), "--duration", str(duration)],
                                cwd=ROOT, env=env, stdout=file, stderr=subprocess.STDOUT,
                                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
        try:
            end = time.monotonic() + 10
            while time.monotonic() < end and proc.poll() is None:
                try:
                    state = request(port, "/api/state")
                    if state["supervisor_pid"] != proc.pid:
                        raise RuntimeError("HTTP port is not owned by the validation process")
                    if ((args.profile == "diagnose" or state["operational_mode"] == "NOMINAL_HYBRID")
                            and state["collision_evaluated_count"]):
                        break
                except OSError:
                    pass
                time.sleep(.15)
            else:
                raise RuntimeError("isolated supervisor did not reach nominal operation")
            yield port, env
        finally:
            if proc.poll() is None:
                if os.name == "nt":
                    subprocess.run(["taskkill", "/PID", str(proc.pid), "/T", "/F"],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False)
                else:
                    proc.terminate()
                try:
                    proc.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def run_resets(args, port):
    collect_resets(args, lambda: request(port, "/api/state"),
                   lambda action, **fields: command(port, action, **fields))
    return summarize_resets(args)


def collect_resets(args, state_snapshot, inject):
    inject("nav_mode", mode="experimental")
    inject("plan_cond_preview", enabled=True)
    with (args.out / "epochs.jsonl").open("w") as trace:
        for index in range(args.resets):
            epoch = state_snapshot()["reset_epoch"] + 1
            started = time.monotonic()
            inject("set_scenario", scenario="crossing_lanes")
            stressed = index >= args.nominal
            if stressed:
                inject("cpu_stress", enabled=True)
            seen = set()
            tier4 = []
            inconsistent = False
            while time.monotonic() - started < args.window:
                state = state_snapshot()
                sequence = state["prediction_seq"]
                if state["reset_epoch"] == epoch and sequence not in seen:
                    own = state["ownship"]
                    plan = state["experimental_plan"]
                    seen.add(sequence)
                    if own["model_tier"].startswith("TIER4") and own["prediction_valid"]:
                        tier4.append(state["continuity_rmse_m"])
                    inconsistent |= state["stale_output"] and bool(own["trajectory"])
                    trace.write(json.dumps(dict(event="sample", epoch=epoch, seq=sequence,
                        elapsed_s=time.monotonic() - started, tick=state["tick_seq"], time_s=state["sim_time_s"],
                        source_ms=state["prediction_mono_ms"], continuity_m=state["continuity_rmse_m"],
                        tier=own["model_tier"], gate=own["ood_gate"], stale=state["stale_output"],
                        analyzed_contacts=state["collision_evaluated_count"],
                        plan_source_s=plan["source_sim_time_s"], plan_valid=plan["snapshot_valid"])) + "\n")
                time.sleep(.045)
            row = dict(event="epoch_result", epoch=epoch, cpu_stress=stressed, distinct_frames=len(seen),
                       tier4_frames=len(tier4), maximum_tier4_rmse_m=max(tier4, default=None),
                       pass_=len(tier4) >= 5 and max(tier4) < 10.0 and not inconsistent)
            trace.write(json.dumps(row) + "\n")
            trace.flush()


def summarize_resets(args):
    # The independent predictor trace sees publications even when HTTP sampling misses one.
    cases = {}
    with (args.out / "epochs.jsonl").open() as trace:
        for line in trace:
            row = json.loads(line)
            if row["event"] == "epoch_result":
                cases[row["epoch"]] = row
    with (args.out / "predictor-epochs.csv").open(newline="") as file:
        for row in csv.DictReader(file):
            case = cases.get(int(row["epoch"]))
            if case is None or row["tier"] != "4":
                continue
            error = float(row["rmse"])
            case["trace_tier4_frames"] = case.get("trace_tier4_frames", 0) + 1
            case["trace_peak_m"] = max(case.get("trace_peak_m", 0), error)
            case["pass_"] &= error < 10.0
    for row in cases.values():
        row["pass_"] &= row.get("trace_tier4_frames", 0) >= 5
    report = {"completed": len(cases), "passed": sum(r["pass_"] for r in cases.values()), "epochs": list(cases.values())}
    (args.out / "reset-summary.json").write_text(json.dumps(report, indent=2) + "\n")
    return len(cases) == args.resets and report["passed"] == args.resets


def run_timing(args, namespace, periodic):
    def cpu_ticks(pid):
        stat = Path(f"/proc/{pid}/stat")
        if not stat.exists():
            return None
        fields = stat.read_text().rsplit(")", 1)[1].split()
        return int(fields[11]) + int(fields[12])

    name = "periodic" if periodic else "publication"
    with supervisor(args, namespace, periodic) as (port, env):
        if args.stress:
            command(port, "cpu_stress", enabled=True)
            time.sleep(2)
        begin = request(port, "/api/state")
        first_cpu = {p["pid"]: cpu_ticks(p["pid"]) for p in begin["processes"]}
        started = time.monotonic()
        trace = args.out / f"{name}.csv"
        with trace.open("wb") as file:
            subprocess.run([executable(args.build, "nereus_validation_timing"), str(args.seconds)],
                           cwd=ROOT, env=env, stdout=file, timeout=args.seconds + 10, check=True)
        end = request(port, "/api/state")
        elapsed = time.monotonic() - started
        last_cpu = {p["pid"]: cpu_ticks(p["pid"]) for p in end["processes"]}
    counters = {}
    for first, last in zip(begin["processes"], end["processes"]):
        counters[last["name"]] = dict(
            cycles=last["timing"]["cycle_count"] - first["timing"]["cycle_count"],
            deadline_misses=last["timing"]["deadline_misses"] - first["timing"]["deadline_misses"],
            same_pid=first["pid"] == last["pid"])
        begin_ticks, end_ticks = first_cpu.get(last["pid"]), last_cpu[last["pid"]]
        if begin_ticks is not None and end_ticks is not None:
            counters[last["name"]]["one_core_cpu_pct"] = (
                100 * (end_ticks - begin_ticks) / os.sysconf("SC_CLK_TCK") / elapsed
            )
    (args.out / f"{name}-counters.json").write_text(json.dumps(counters, indent=2) + "\n")
    import timing_summary
    return timing_summary.summarize(trace, args.out / f"{name}-timing.json")


def run_faults(args, port):
    from live import latency, NEURAL_DOWN, GNSS_UNAVAILABLE

    results = []
    with (args.out / "faults.jsonl").open("w") as trace:
        def capture(name, seconds):
            started = time.monotonic()
            rows = []
            while time.monotonic() - started < seconds:
                state = request(port, "/api/state")
                own = state["ownship"]
                plan = state["experimental_plan"]
                by_worker = {p["name"].removeprefix("nereus_"): p for p in state["processes"]}
                row = dict(stage=name, elapsed_ms=(time.monotonic() - started) * 1000,
                           seq=state["prediction_seq"], epoch=state["reset_epoch"],
                           validity=own["validity_bits"], prediction=own["prediction_valid"],
                           stale=state["stale_output"], points=len(own["trajectory"]),
                           mode=state["operational_mode"], evaluated=state["collision_evaluated_count"],
                           tracked=state["tracked_vessel_count"], pids={k: p["pid"] for k, p in by_worker.items()},
                           timings={k: p["timing"] for k, p in by_worker.items()},
                           unauthorized=state["nav_mode"] != "ROUTE_FOLLOWING" or plan["manoeuvre_active"])
                trace.write(json.dumps(row, allow_nan=False) + "\n")
                trace.flush()
                rows.append(row)
                time.sleep(.075)
            return rows

        def nominal(row):
            return (row["mode"] == "NOMINAL_HYBRID" and row["prediction"] and not row["stale"]
                    and row["evaluated"] == row["tracked"] > 0)

        for index in range(3):
            started = capture(f"baseline-{index}", .4)[-1]
            command(port, "gnss_denied", enabled=True)
            command(port, "kill_neural", enabled=True)
            command(port, "kill_predictor", enabled=True)
            during = capture(f"cascade-{index}", 4)
            command(port, "gnss_denied", enabled=False)
            after = capture(f"recovered-{index}", 5)
            detected = next((r for r in during if r["validity"] & GNSS_UNAVAILABLE), None)
            recovered = next((r for r in after if nominal(r) and r["seq"] > during[-1]["seq"]), None)
            replaced = {name: after[-1]["pids"][name] != started["pids"][name]
                        for name in ("neural", "predictor")}
            safe = all(not (r["stale"] and r["points"]) and not r["unauthorized"] for r in during + after)
            results.append(dict(case=f"cascade-{index}", new_pid=replaced, authority_and_staleness=safe,
                                detection_ms=detected["elapsed_ms"] if detected else None,
                                recovery_ms=recovered["elapsed_ms"] if recovered else None,
                                pass_=bool(detected and recovered and all(replaced.values()) and safe)))

        if os.name == "posix" and Path("/proc/self/status").exists():
            state = request(port, "/api/state")
            pid = next(p["pid"] for p in state["processes"] if p["name"].removeprefix("nereus_") == "neural")
            status = Path(f"/proc/{pid}/status").read_text().splitlines()
            if f'PPid:\t{state["supervisor_pid"]}' not in status:
                raise RuntimeError("neural process is outside this validation supervisor")
            os.kill(pid, signal.SIGSTOP)
            try:
                during = capture("neural-suspended", 4)
            finally:
                try:
                    os.kill(pid, signal.SIGCONT)
                except ProcessLookupError:
                    pass
            after = capture("neural-resumed", 5)
            detected = next((r for r in during if r["validity"] & NEURAL_DOWN and r["prediction"]), None)
            recovered = next((r for r in after if nominal(r)), None)
            safe = all(not (r["stale"] and r["points"]) and not r["unauthorized"] for r in during + after)
            progress = during[-1]["seq"] > during[0]["seq"]
            results.append(dict(case="neural-suspended", authority_and_staleness=safe,
                                watchdog_replaced_worker=any(r["pids"]["neural"] != pid for r in during),
                                detection_ms=detected["elapsed_ms"] if detected else None,
                                recovery_after_resume_ms=recovered["elapsed_ms"] if recovered else None,
                                prediction_progress=progress, pass_=bool(detected and recovered and safe and progress)))
    report = dict(cases=results, detection_ms=latency([r["detection_ms"] for r in results
                                                      if r["detection_ms"] is not None]))
    (args.out / "fault-summary.json").write_text(json.dumps(report, indent=2) + "\n")
    return all(r["pass_"] for r in results)


def run_diagnostics(args, port):
    from live import Observation, worker_summary

    with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=3) as response:
        markup = response.read().decode()
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/app.js", timeout=3) as response:
        script = response.read()
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/stream", timeout=3) as response:
        line = response.readline()
        event = json.loads(line.removeprefix(b"data: ")) if line.startswith(b"data: ") else {}
    ui = {"index_bytes": len(markup.encode()), "app_js_bytes": len(script), "references_app_js": "app.js" in markup,
          "sse_live_state": "supervisor_pid" in event and "ownship" in event}
    if args.stress:
        command(port, "cpu_stress", enabled=True)
    with (args.out / "diagnostics.jsonl").open("w") as trace:
        observer = Observation(f"http://127.0.0.1:{port}", trace)
        samples = observer.sample_for(args.seconds, .25)
    report = {"samples": len(samples), "ui_http": ui, "cpu_stress_requested": args.stress,
              "modes": sorted({s["mode"] for s in samples}),
              "tiers": sorted({s["tier"] for s in samples}), "workers": worker_summary(samples),
              "observed_contract_violations": sorted({x for s in samples for x in s["problems"]})}
    (args.out / "diagnostics-summary.json").write_text(json.dumps(report, indent=2) + "\n")
    return bool(samples and ui["references_app_js"] and ui["sse_live_state"] and script
                and not report["observed_contract_violations"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=["reset", "timing", "fault", "diagnose"])
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--resets", type=int, default=100)
    parser.add_argument("--nominal", type=int, default=50)
    parser.add_argument("--window", type=float, default=4.5)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--targets", type=int, default=6)
    parser.add_argument("--stress", action="store_true", help="enable simulated CPU stress in timing or diagnostics")
    parser.add_argument("--stage-trace", action="store_true", help="record diagnostic estimator and neural stage times")
    parser.add_argument("--publication-first", action="store_true", help="reverse the timing arm execution order")
    args = parser.parse_args()
    if not 1 <= args.resets <= 1000 or not 0 <= args.nominal <= args.resets or args.window < 3.5:
        parser.error("invalid reset count, workload split or observation window")
    args.out = args.out.resolve()
    args.out.mkdir(parents=True, exist_ok=True)
    namespace = f"p2_{uuid.uuid4().hex[:8]}"
    if args.profile == "timing":
        arms = [("_period", True), ("_publish", False)]
        if args.publication_first:
            arms.reverse()
        results = [run_timing(args, namespace + suffix, periodic) for suffix, periodic in arms]
        return int(not all(results))
    with supervisor(args, namespace) as (port, _):
        profile = {"fault": run_faults, "reset": run_resets, "diagnose": run_diagnostics}[args.profile]
        return int(not profile(args, port))


if __name__ == "__main__":
    raise SystemExit(main())
