#!/usr/bin/env python3
"""Paired, isolated AUTO/ECO runs using the production workers and a validation timing observer."""
import argparse
import collections
import csv
import ctypes
import io
import json
import math
import os
from pathlib import Path
import socket
import subprocess as sp
import sys
import tempfile
import time
import urllib.error
import urllib.request
import uuid


ROOT = Path(__file__).resolve().parents[1]
SEED = 20261215
CASES = {
    "clear6": ("open_sea", 6, True, False, False),
    "clear6_load": ("open_sea", 6, True, True, False),
    "dense128": ("crossing_lanes", 128, False, False, False),
    "dense128_load": ("crossing_lanes", 128, False, True, False),
    "transition6": ("open_sea", 6, True, False, True),
}


def api(base, **data):
    req = urllib.request.Request(base + ("/api/fault" if data else "/api/state"),
                                 data=json.dumps(data).encode() if data else None,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=3) as reply:
        return json.load(reply)


def select_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def wait_until(base, check, duration=12):
    until = time.perf_counter() + duration
    while time.perf_counter() < until:
        try:
            state = api(base)
            if check(state):
                return state
        except (OSError, ValueError):
            pass
        time.sleep(0.08)
    raise RuntimeError(f"simulator did not reach expected state on {base}")


def win_api():
    api = ctypes.windll.kernel32
    api.GetCurrentProcess.restype = ctypes.c_void_p
    api.OpenProcess.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32]
    api.OpenProcess.restype = ctypes.c_void_p
    api.CloseHandle.argtypes = [ctypes.c_void_p]
    api.GetProcessTimes.argtypes = [ctypes.c_void_p] + [ctypes.POINTER(ctypes.c_uint64)] * 4
    api.GetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t),
                                          ctypes.POINTER(ctypes.c_size_t)]
    api.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    return api


def burn(core):
    if sys.platform == "win32":
        win = win_api()
        if not win.SetProcessAffinityMask(win.GetCurrentProcess(), 1 << core):
            raise ctypes.WinError()
    else:
        os.sched_setaffinity(0, {core})
    while True:
        deadline = time.perf_counter() + 0.016
        while time.perf_counter() < deadline:
            pass
        time.sleep(0.012)


class Processes:
    def __init__(self, state):
        self.pids = {r["name"]: r["pid"] for r in state["processes"]}
        self.pids["nereus_supervisor"] = state["supervisor_pid"]
        self.burners = []
        self.handles = {}
        if sys.platform == "win32":
            self.win = win_api()
            self.handles = {name: self.win.OpenProcess(0x0400 | 0x0200, False, pid)
                            for name, pid in self.pids.items()}
            if not all(self.handles.values()):
                self.close()
                raise RuntimeError("could not open all six process handles")

    def contend(self):
        if self.handles:
            own, system = ctypes.c_size_t(), ctypes.c_size_t()
            if not self.win.GetProcessAffinityMask(self.win.GetCurrentProcess(), ctypes.byref(own),
                                                   ctypes.byref(system)):
                raise ctypes.WinError()
            available = [i for i in range(64) if own.value & (1 << i)]
        else:
            available = sorted(os.sched_getaffinity(0))
        cores = available[4:8:2] if len(available) >= 8 else available[:2]
        if len(cores) != 2:
            raise RuntimeError("external load fixture requires two logical processors")
        for role in ("nereus_collision", "nereus_predictor", "nereus_neural"):
            if self.handles:
                if not self.win.SetProcessAffinityMask(self.handles[role], sum(1 << x for x in cores)):
                    raise ctypes.WinError()
            else:
                os.sched_setaffinity(self.pids[role], cores)
        for core in cores:
            opt = {"creationflags": sp.ABOVE_NORMAL_PRIORITY_CLASS} if self.handles else {}
            self.burners.append(sp.Popen([sys.executable, __file__, "--burn", str(core)], **opt))
        return cores

    def snapshot(self):
        if self.handles:
            result = {}
            for role, handle in self.handles.items():
                times = [ctypes.c_uint64() for _ in range(4)]
                if not self.win.GetProcessTimes(handle, *(ctypes.byref(t) for t in times)):
                    raise ctypes.WinError()
                result[role] = (times[2].value + times[3].value) / 1e7
            return result
        ticks = os.sysconf("SC_CLK_TCK")
        cpu = {}
        for role, pid in self.pids.items():
            fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            cpu[role] = (int(fields[11]) + int(fields[12])) / ticks
        return cpu

    def close(self):
        for process in self.burners:
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=5)
        for handle in filter(None, self.handles.values()):
            self.win.CloseHandle(handle)


def distribution(values):
    if not values:
        return None
    values = sorted(values)
    result = {"n": len(values), "min": round(values[0], 4), "max": round(values[-1], 4)}
    for q in (50, 95, 99):
        rank = (len(values)-1)*q/100
        lower, upper = math.floor(rank), math.ceil(rank)
        result[f"p{q}"] = round(values[lower] + (rank-lower)*(values[upper]-values[lower]), 4)
    return result


def sample(state, seconds):
    exp = state["experimental_plan"]
    own = state["ownship"]
    contacts = state["targets"]
    return {
        "s": round(seconds, 4), "sim_s": state["sim_time_s"], "seed": state["world_seed"],
        "nav": state["nav_mode"], "prediction_seq": state["prediction_seq"],
        "collision_seq": state["collision_prediction_seq"], "tracked": state["tracked_vessel_count"],
        "assessed": state["collision_evaluated_count"], "stale": state["stale_output"],
        "valid": own["prediction_valid"], "tier": own["model_tier"], "reason": own["degradation_reason"],
        "min_range": min((x["range_m"] for x in contacts if "range_m" in x), default=None),
        "min_cpa": min((x["nonlinear_cpa_m"] for x in contacts if "nonlinear_cpa_m" in x), default=None),
        "risk_tiers": collections.Counter(x.get("risk_tier", "") for x in contacts),
        "encounters": collections.Counter(x.get("encounter", "") for x in contacts),
        "xte_abs": abs(state["route_progress"]["xtd_m"]),
        "plan": {k: exp[k] for k in ("enabled", "snapshot_valid", "source_sim_time_s", "search_profile",
                                      "manoeuvre_active", "infeasible", "min_cpa_m", "min_hull_clearance_m",
                                      "search_us", "search_budget_exhausted", "termination_reason")},
        "work": state["helmfish"],
    }


def analyse(rows, trace, cpu0, cpu1, elapsed, events):
    prediction = {r["prediction_seq"]: r for r in trace if r["event"] == "P"}
    collision = [r for r in trace if r["event"] == "C"]
    gaps = lambda series: [(int(b["mono_ns"]) - int(a["mono_ns"]))/1e6 for a,b in zip(series, series[1:])]
    handoff = [(int(r["mono_ns"]) - int(prediction[r["prediction_seq"]]["mono_ns"]))/1e6
               for r in collision if r["prediction_seq"] in prediction]
    work0, work1 = rows[0]["work"], rows[-1]["work"]
    changes = {key: work1[key]-work0[key] for key in ("searches_executed", "searches_avoided", "plan_reuses",
                                                     "plan_invalidations", "safety_overrides", "discarded_results")}
    cpu_ms = {role: round(1000*(cpu1[role]-value), 3) for role, value in cpu0.items()}
    active_index = next((i for i, row in enumerate(rows) if row["work"]["eco_active"]), None)
    transition_rows = []
    for event in events:
        prior = [row for row in rows if row["s"] <= event["s"]]
        after = [row for row in rows if row["s"] >= event["s"]]
        if prior and prior[-1]["work"]["eco_active"]:
            end = next((r for r in after if not r["work"]["eco_active"] or
                        r["work"]["safety_overrides"] > prior[-1]["work"]["safety_overrides"]), None)
            if end:
                transition_rows.append({"action": event["action"],
                                        "sampled_upper_ms": 1000*(end["s"]-event["s"]),
                                        "reason": end["work"]["last_transition"]})
    plans = {r["plan"]["source_sim_time_s"]: r["plan"] for r in rows if r["plan"]["snapshot_valid"]}
    return {
        "elapsed_s": round(elapsed, 3), "cpu_ms": cpu_ms,
        "pipeline_cpu_pct_one_core": round(sum(cpu_ms.values()) / elapsed / 10, 3),
        "planner_cpu_ms": work1["planner_cpu_ms"] - work0["planner_cpu_ms"]
            if work0["planner_cpu_ms"] is not None and work1["planner_cpu_ms"] is not None else None,
        "gate_cpu_ms": work1["eco_gate_cpu_ms"] - work0["eco_gate_cpu_ms"]
            if work0["eco_gate_cpu_ms"] is not None and work1["eco_gate_cpu_ms"] is not None else None,
        "planner_cpu_cycles": work1["planner_cpu_cycles"] - work0["planner_cpu_cycles"],
        "gate_cpu_cycles": work1["eco_gate_cpu_cycles"] - work0["eco_gate_cpu_cycles"],
        "work_delta": changes,
        "searches_per_min": round(changes["searches_executed"]*60/(rows[-1]["s"]-rows[0]["s"]), 3),
        "planner_execution_ms": distribution([p["search_us"]/1000 for p in plans.values() if p["search_us"]]),
        "plan_cpa_m": distribution([p["min_cpa_m"] for p in plans.values()]),
        "plan_hull_clearance_m": distribution([p["min_hull_clearance_m"] for p in plans.values()]),
        "infeasible_plan_snapshots": sum(p["infeasible"] for p in plans.values()),
        "budget_limited_plan_snapshots": sum(p["search_budget_exhausted"] for p in plans.values()),
        "first_eco_active_s": rows[active_index]["s"] if active_index is not None else None,
        "overrides_observed": transition_rows,
        "timing": {
            "prediction_gap_ms": distribution(gaps(list(prediction.values()))),
            "collision_gap_ms": distribution(gaps(collision)), "prediction_to_risk_ms": distribution(handoff),
            "prediction_execution_misses": sum(float(r["work_us"]) > 100000 for r in prediction.values()),
            "collision_execution_misses": sum(float(r["work_us"]) > 100000 for r in collision),
        },
        "range_m": distribution([r["min_range"] for r in rows if r["min_range"] is not None]),
        "cpa_m": distribution([r["min_cpa"] for r in rows if r["min_cpa"] is not None]),
        "abs_route_deviation_m": distribution([r["xte_abs"] for r in rows]),
        "count": len(rows), "valid_collision_samples": sum(r["valid"] and not r["stale"] and
                                                          r["assessed"] == r["tracked"] for r in rows),
        "sampled_tiers": collections.Counter(r["tier"] for r in rows),
        "effective_profiles": collections.Counter(r["work"]["effective_profile"] for r in rows),
        "events": events,
    }


def run_case(args, key, arm, rep):
    scenario, contacts, clear, stress, transitions = CASES[key]
    seconds = args.seconds + (4 if transitions else 0)
    label = f"{key}-{arm}-r{rep}"
    out = args.out
    exe = ".exe" if sys.platform == "win32" else ""
    env = dict(os.environ, NEREUS_RT_NS="eco_pair_" + uuid.uuid4().hex[:12])
    env.pop("NEREUS_RT_COLLISION_PERIODIC", None)
    if clear:
        env["NEREUS_RT_TEST_ECO_CLEAR_TRAFFIC"] = "1"
    else:
        env.pop("NEREUS_RT_TEST_ECO_CLEAR_TRAFFIC", None)
    port = select_port()
    base = f"http://127.0.0.1:{port}"
    cmd = [args.build / ("nereus_supervisor" + exe), "--asset-root", args.assets,
           "--viz-dir", args.assets / "visualization", "--http-port", str(port),
           "--scenario", scenario, "--targets", str(contacts), "--duration", str(seconds+6)]
    actions = [(1.8, {"action":"neural_fault","enabled":True}), (3.4, {"action":"neural_fault","enabled":False}),
               (5.4, {"action":"traffic_behavior","behavior":"stress"}),
               (7.2, {"action":"set_scenario","scenario":"crossing_lanes"})] if transitions else []
    rows, events = [], []
    processes = observer = None
    trace_path = out / f"{label}-timing.csv"
    with (out / f"{label}.log").open("wb") as log, trace_path.open("wb") as capture:
        proc = sp.Popen(cmd, cwd=tempfile.gettempdir(), env=env, stdout=log, stderr=log)
        try:
            initial = wait_until(base, lambda s: all(p["pid"] for p in s["processes"]))
            check_startup(initial)
            processes = Processes(initial)
            cores = processes.contend() if stress else []
            api(base, action="helmfish_eco", enabled=arm == "eco")
            api(base, action="encounter_director", enabled=False)
            api(base, action="world_seed", seed=SEED)
            api(base, action="set_scenario", scenario=scenario)
            try:
                api(base, action="helmfish_profile", profile="invalid-fixture")
                raise RuntimeError("unknown strategic profile was accepted")
            except urllib.error.HTTPError as error:
                if error.code != 400:
                    raise
            wait_until(base, lambda s: s["sim_time_s"] >= 3.6 and s["collision_evaluated_count"] == contacts
                       and s["helmfish"]["requested_profile"] == "AUTO"
                       and s["helmfish"]["eco_requested"] == (arm == "eco"))
            cpu0 = processes.snapshot()
            started = time.perf_counter()
            observer = sp.Popen([args.build / ("nereus_validation_timing"+exe), str(seconds)],
                                cwd=tempfile.gettempdir(), env=env, stdout=capture)
            while time.perf_counter() - started < seconds:
                elapsed = time.perf_counter() - started
                if actions and elapsed >= actions[0][0]:
                    _, event = actions.pop(0)
                    event_at = time.perf_counter() - started
                    api(base, **event)
                    events.append(dict(event, s=event_at))
                state = api(base)
                rows.append(sample(state, time.perf_counter() - started))
                time.sleep(0.115)
            cpu1 = processes.snapshot()
            elapsed = time.perf_counter() - started
            if observer.wait(timeout=6):
                raise RuntimeError("publication observer failed")
        finally:
            if observer and observer.poll() is None:
                observer.wait(timeout=seconds+3)
            if processes:
                processes.close()
            if proc.wait(timeout=seconds+9):
                raise RuntimeError(f"{label} exited unsuccessfully")
    trace = list(csv.DictReader(io.StringIO(trace_path.read_text())))
    result = analyse(rows, trace, cpu0, cpu1, elapsed, events)
    result.update(label=label, case=key, arm=arm, repetition=rep, affected_cores=cores)
    (out / f"{label}-samples.json").write_text(json.dumps(rows, indent=2))
    print(label, result["work_delta"], result["pipeline_cpu_pct_one_core"],
          result["planner_cpu_ms"], result["effective_profiles"], flush=True)
    return result


def check_startup(state):
    work = state["helmfish"]
    if (state["fault_controls"]["nav_mode"] != "EXPERIMENTAL_AVOIDANCE"
            or work["requested_profile"] != "AUTO" or not work["eco_requested"]):
        raise RuntimeError("expected Strategic avoidance with AUTO and ECO enabled")


def probe_profiles(base):
    initial = wait_until(base, lambda s: s["helmfish"]["searches_executed"] > 0)
    check_startup(initial)
    api(base, action="encounter_director", enabled=False)
    api(base, action="set_scenario", scenario="open_sea")
    evidence = {"platform": initial["runtime_platform"], "genuine_qnx": initial["genuine_qnx"],
                "startup": sample(initial, 0), "profiles": {}}
    for selected, resolved in (("auto", "NORMAL"), ("normal", "NORMAL"), ("deep", "DEEP"),
                               ("emergency", "EMERGENCY"), ("swarm", "SWARM_SURVIVAL")):
        before = api(base)["helmfish"]["searches_avoided"]
        api(base, action="helmfish_profile", profile=selected)
        api(base, action="traffic_behavior", behavior="independent")
        requested = resolved if selected != "auto" else "AUTO"
        active = wait_until(base, lambda s: s["helmfish"]["eco_active"]
                            and s["helmfish"]["requested_profile"] == requested
                            and s["helmfish"]["effective_search_profile"] == resolved
                            and s["helmfish"]["searches_avoided"] > before
                            and s["collision_evaluated_count"] == 6)
        started = time.perf_counter()
        api(base, action="traffic_behavior", behavior="stress")
        override = wait_until(base, lambda s: not s["helmfish"]["eco_active"]
                              and s["helmfish"]["eco_requested"]
                              and s["helmfish"]["effective_search_profile"] == resolved
                              and s["helmfish"]["searches_executed"] > active["helmfish"]["searches_executed"]
                              and s["helmfish"]["safety_overrides"] > active["helmfish"]["safety_overrides"]
                              and s["collision_evaluated_count"] == 6)
        evidence["profiles"][requested] = {"active": sample(active, 0), "override": sample(override, 0),
                                          "sampled_override_upper_ms": (time.perf_counter() - started) * 1000}
    api(base, action="helmfish_eco", enabled=False)
    off = wait_until(base, lambda s: not s["helmfish"]["eco_requested"]
                     and s["helmfish"]["effective_profile"] == "SWARM_SURVIVAL")
    api(base, action="nav_mode", mode="route")
    disabled = wait_until(base, lambda s: s["nav_mode"] == "ROUTE_FOLLOWING"
                          and s["helmfish"]["effective_profile"] == "DISABLED"
                          and not s["experimental_plan"]["enabled"] and s["collision_evaluated_count"] == 6)
    api(base, action="reset_all")
    reset = wait_until(base, lambda s: s["nav_mode"] == "EXPERIMENTAL_AVOIDANCE"
                       and s["helmfish"]["effective_profile"] != "WAITING")
    check_startup(reset)
    evidence.update(eco_off=sample(off, 0), planner_disabled=sample(disabled, 0), reset=sample(reset, 0))
    return evidence


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path)
    parser.add_argument("--assets", type=Path, default=ROOT)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--seconds", type=int, default=8)
    parser.add_argument("--repeats", type=int, default=2)
    parser.add_argument("--cases", nargs="+", choices=CASES, default=list(CASES))
    parser.add_argument("--burn", type=int)
    parser.add_argument("--probe", help="Run an activation and override check against a dedicated validation instance")
    parser.add_argument("--profiles-probe", help="Verify ECO and full effort under every profile on a validation instance")
    args = parser.parse_args()
    if args.burn is not None:
        burn(args.burn)
        return
    if args.profiles_probe:
        result = probe_profiles(args.profiles_probe)
        args.out.write_text(json.dumps(result, indent=2))
        print(result["platform"], ", ".join(result["profiles"]), flush=True)
        return
    if args.probe:
        initial = wait_until(args.probe, lambda s: s["helmfish"]["searches_executed"] > 0)
        check_startup(initial)
        for action in ({"action":"encounter_director","enabled":False},
                       {"action":"set_scenario","scenario":"open_sea"}):
            api(args.probe, **action)
        activated = time.perf_counter()
        active = wait_until(args.probe, lambda s: s["helmfish"]["eco_active"])
        activation_ms = (time.perf_counter()-activated)*1000
        active = wait_until(args.probe, lambda s: s["helmfish"]["eco_active"] and
                            s["helmfish"]["searches_avoided"] > 0)
        started = time.perf_counter()
        api(args.probe, action="traffic_behavior", behavior="stress")
        override = wait_until(args.probe, lambda s: not s["helmfish"]["eco_active"] and
                              s["helmfish"]["safety_overrides"] > active["helmfish"]["safety_overrides"])
        upper_ms = (time.perf_counter()-started)*1000
        api(args.probe, action="set_scenario", scenario="crossing_lanes")
        api(args.probe, action="neural_fault", enabled=True)
        fallback = wait_until(args.probe, lambda s: s["ownship"]["model_tier"] == "TIER3_PHYSICS_IMEX"
                              and s["collision_evaluated_count"] > 0 and not s["helmfish"]["eco_active"])
        api(args.probe, action="nav_mode", mode="route")
        disabled = wait_until(args.probe, lambda s: s["helmfish"]["effective_profile"] == "DISABLED" and
                              not s["experimental_plan"]["enabled"] and s["collision_evaluated_count"] > 0)
        result = {stage: sample(state, 0) for stage, state in
                  (("initial", initial), ("active", active), ("override", override),
                   ("fallback", fallback), ("disabled", disabled))}
        result["platform"] = active["runtime_platform"]
        result["genuine_qnx"] = active["genuine_qnx"]
        result["sampled_activation_upper_ms_from_scenario_ack"] = activation_ms
        result["sampled_override_upper_ms"] = upper_ms
        args.out.write_text(json.dumps(result, indent=2))
        print(result["platform"], f"override observed within {upper_ms:.1f} ms", flush=True)
        return
    args.build, args.assets, args.out = (p.resolve() for p in (args.build, args.assets, args.out))
    args.out.mkdir(parents=True, exist_ok=True)
    results = []
    for rep in range(1, args.repeats+1):
        for case in (args.cases if rep%2 else reversed(args.cases)):
            for mode in (("auto", "eco") if rep%2 else ("eco", "auto")):
                results.append(run_case(args, case, mode, rep))
                (args.out / "paired.json").write_text(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
