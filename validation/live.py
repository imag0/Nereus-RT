"""Black-box campaigns against an isolated NEREUS supervisor HTTP endpoint."""

from http.client import HTTPException
import json
import math
from pathlib import Path
import statistics
import subprocess
import time
import urllib.request


WORKERS = ("telemetry", "estimator", "neural", "predictor", "collision")
DEADLINE_US = dict(zip(WORKERS, (20_000, 20_000, 30_000, 100_000, 100_000)))
NEURAL_DOWN = 1 << 4
GNSS_UNAVAILABLE = 1
RADAR_UNAVAILABLE = 1 << 2
SCALE = (6, 16, 48, 128, 256, 512, 1024, 2048, 4096, 10000)


def _reject_constant(token):
    raise ValueError(f"non-finite JSON token {token}")


class Observation:
    def __init__(self, url, output):
        self.url = url.rstrip("/")
        self.out = output
        self.start = time.perf_counter()
        self.observation_errors = 0

    def now(self):
        return (time.perf_counter() - self.start) * 1000

    def record(self, **row):
        row["observer_ms"] = self.now()
        self.out.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
        self.out.flush()
        return row

    def request(self, path, command=None):
        data = json.dumps(command).encode() if command is not None else None
        req = urllib.request.Request(self.url + path, data=data,
                                     headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=4) as response:
            return json.load(response, parse_constant=_reject_constant)

    def set(self, action, **arguments):
        issued = self.now()
        reply = self.request("/api/fault", {"action": action, **arguments})
        self.record(event="inject", action=action, arguments=arguments,
                    issued_ms=issued, response=reply)
        if not isinstance(reply, dict) or reply.get("ok") is not True:
            raise RuntimeError(f"fault command rejected: {action}")
        return issued

    def sample(self):
        start = self.now()
        try:
            state = self.request("/api/state")
            return self._record_sample(state, start)
        except (OSError, HTTPException, ValueError, TypeError, KeyError) as error:
            self.observation_errors += 1
            self.record(event="sample_error", detail=str(error))
            return None

    def _record_sample(self, state, start):
        own = state["ownship"]
        tracks = state["targets"]
        workers = state["processes"]
        if [worker["name"] for worker in workers] != [f"nereus_{name}" for name in WORKERS]:
            raise ValueError("unexpected worker inventory in state observation")
        if any(not isinstance(worker[field], int) for worker in workers for field in ("pid", "restarts")):
            raise ValueError("invalid worker identity or restart count in state observation")
        trajectory = own["trajectory"]
        times = [point["t"] for point in trajectory]
        covariance_ok = all(
            p["cov_xx"] >= 0 and p["cov_yy"] >= 0 and
            p["cov_xx"] * p["cov_yy"] - p["cov_xy"] ** 2 >=
            -1e-8 * max(1.0, p["cov_xx"] * p["cov_yy"]) and p["a"] >= p["b"] >= 0
            for p in trajectory
        )
        stale = state["stale_output"]
        problems = []
        if not covariance_ok:
            problems.append("ownship covariance or ellipse")
        if times and (times[0] != 1 or times[-1] != 120 or sorted(set(times)) != times):
            problems.append("ownship horizon order")
        if stale and times:
            problems.append("published stale trajectory")
        if (state["nav_mode"] != "ROUTE_FOLLOWING" or
                state["experimental_plan"]["manoeuvre_active"]):
            problems.append("unexpected navigation mode")
        if len(tracks) > 256 or state["collision_evaluated_count"] > 256:
            problems.append("track cap")

        return self.record(
            event="sample", http_ms=self.now() - start, tick=state["tick_seq"],
            supervisor=state["supervisor_pid"],
            seq=state["prediction_seq"], epoch=state["reset_epoch"],
            sim_s=state["sim_time_s"], app_ms=state["snapshot_ts_ms"],
            prediction_ms=state["prediction_mono_ms"], age_ms=state["prediction_age_ms"],
            stale=stale, prediction=own["prediction_valid"], tier=own["model_tier"],
            model=own["executed_model"], mode=state["operational_mode"],
            validity=own["validity_bits"], uncertainty=own["uncertainty_scale"],
            trajectory_points=len(times), health=state["sensor_health"],
            simulated=state["simulated_vessel_count"], tracked=state["tracked_vessel_count"],
            predicted=sum(bool(t.get("trajectory")) for t in tracks),
            evaluated=state["collision_evaluated_count"], spawn=state["spawn_events_total"],
            despawn=state["despawn_events_total"], p=workers, problems=problems,
        )

    def sample_for(self, seconds, period):
        until = self.now() + seconds * 1000
        samples = []
        while self.now() < until:
            start = time.monotonic()
            sample = self.sample()
            if sample is not None:
                samples.append(sample)
            time.sleep(max(0, period - (time.monotonic() - start)))
        return samples

    def ready(self):
        for _ in range(50):
            sample = self.sample()
            if (sample and sample["tier"].startswith("TIER4") and not sample["stale"] and
                    all(p["service_ready"] for p in sample["p"]) and sample["evaluated"]):
                return sample
            time.sleep(0.2)
        raise RuntimeError("isolated pipeline did not publish nominal hybrid and collision output")


def latency(values):
    values = sorted(values)
    if not values:
        return None
    result = {"samples": len(values), "min": values[0], "max": values[-1],
              "mean": statistics.fmean(values), "stddev": statistics.pstdev(values)}
    for label, q in (("p50", .5), ("p90", .9), ("p95", .95), ("p99", .99), ("p999", .999)):
        k = q * (len(values) - 1)
        start, end = math.floor(k), math.ceil(k)
        result[label] = values[start] + (values[end] - values[start]) * (k - start)
    return result


def worker_summary(samples):
    report = {}
    for index, name in enumerate(WORKERS):
        timing_samples = []
        groups = {}
        previous_cycle = None
        for row in samples:
            worker = row["p"][index]
            timing = worker["timing"]
            cycle = (worker["pid"], timing["cycle_count"])
            if cycle != previous_cycle and cycle[1]:
                timing_samples.append(timing["last_us"])
                previous_cycle = cycle
            groups.setdefault(worker["pid"], []).append(worker)
        cycles = misses = restarts = 0
        for group in groups.values():
            first, last = group[0], group[-1]
            cycles += last["timing"]["cycle_count"] - first["timing"]["cycle_count"]
            misses += last["timing"]["deadline_misses"] - first["timing"]["deadline_misses"]
            restarts += last["restarts"] - first["restarts"]
        report[name] = dict(cycles=cycles, deadline_misses=misses, configured_us=DEADLINE_US[name],
                            missed_rate=misses / cycles if cycles > 0 else None,
                            pid_changes=max(0, len(groups) - 1), restarts_within_pid=restarts,
                            sampled_execution_us=latency(timing_samples))
    return report


def summarize(samples):
    if len(samples) < 2:
        return {"pass_": False, "samples": len(samples)}
    first, last = samples[0], samples[-1]
    elapsed_s = (last["observer_ms"] - first["observer_ms"]) / 1000
    workers = worker_summary(samples)
    fresh = all(not s["stale"] and s["prediction"] and s["trajectory_points"] for s in samples)
    problems = sorted({problem for s in samples for problem in s["problems"]})
    cadence_samples = []
    for a, b in zip(samples, samples[1:]):
        if b["seq"] == a["seq"] + 1 and a["epoch"] == b["epoch"]:
            cadence_samples.append(b["prediction_ms"] - a["prediction_ms"])
    return dict(pass_=fresh and not problems and all(
        p["cycles"] > 0 and p["deadline_misses"] == 0 and p["pid_changes"] == 0
        for p in workers.values()), samples=len(samples), sample_span_s=elapsed_s,
        tick_delta=last["tick"] - first["tick"], prediction_delta=last["seq"] - first["seq"],
        prediction_hz=(last["seq"] - first["seq"]) / elapsed_s,
        http_ms=latency([r["http_ms"] for r in samples]),
        prediction_cadence_ms=latency(cadence_samples), workers=workers, fresh=fresh,
        problems=problems, volumes={k: last[k] for k in ("simulated", "tracked", "predicted", "evaluated")},
        spawn_delta=last["spawn"] - first["spawn"], despawn_delta=last["despawn"] - first["despawn"])


def scale(observer, seconds):
    observer.ready()
    results = []
    for cpu_stress in (False, True):
        observer.set("cpu_stress", enabled=cpu_stress)
        for count in (SCALE if not cpu_stress else (48, 256, 2048, 10000)):
            observer.set("target_count", count=count)
            observer.sample_for(2, 0.5)
            samples = observer.sample_for(seconds, 0.35)
            row = summarize(samples)
            row.update(cpu_stress=cpu_stress, requested=count)
            row["pass_"] = row.get("pass_", False) and (
                row["volumes"]["simulated"] == count and row["volumes"]["tracked"] > 0 and
                row["volumes"]["predicted"] == row["volumes"]["tracked"] == row["volumes"]["evaluated"]
            )
            results.append(row)
            observer.record(event="scale_result", result=row)
    observer.set("cpu_stress", enabled=False)
    observer.set("target_count", count=6)
    return results


def faults(observer):
    # Predeclared bounds are from observer issue to the first qualifying HTTP sample.
    # Application watchdog timestamps, where exposed, are reported separately.
    results = []
    for name, actions, predicate in [
        ("neural_disabled", ["neural_fault"], lambda r: bool(r["validity"] & NEURAL_DOWN)),
        ("gnss_denial", ["gnss_denied"], lambda r: bool(r["validity"] & GNSS_UNAVAILABLE)),
        ("gnss_jump", ["gnss_corrupted"], lambda r: r["health"]["gnss_corrupted_active"]),
        ("radar_denial", ["radar_denied"], lambda r: bool(r["validity"] & RADAR_UNAVAILABLE)),
        ("gnss_radar_neural", ["gnss_denied", "radar_denied", "neural_fault"],
         lambda r: r["validity"] & (NEURAL_DOWN | GNSS_UNAVAILABLE | RADAR_UNAVAILABLE) ==
         (NEURAL_DOWN | GNSS_UNAVAILABLE | RADAR_UNAVAILABLE)),
    ]:
        before = observer.ready()
        t0 = observer.set(actions[0], enabled=True)
        for action in actions[1:]:
            observer.set(action, enabled=True)
        during = observer.sample_for(4, 0.1)
        center = next((r for r in during if predicate(r)), None)
        clear = observer.set(actions[0], enabled=False)
        for action in actions[1:]:
            observer.set(action, enabled=False)
        after = observer.sample_for(5, 0.15)
        recovered = next((r for r in after if not predicate(r) and
                          r["tier"].startswith("TIER4") and not r["stale"]), None)
        continued = bool(during) and during[-1]["seq"] > before["seq"] and all(
            r["prediction"] and not r["stale"] and not r["problems"] and r["evaluated"] > 0
            for r in during
        )
        fallback = next((r for r in during if r["mode"] == "DEGRADED_PHYSICS_FALLBACK"), None)
        row = dict(name=name, pass_=bool(center and recovered and continued),
                   detect_ms=center["observer_ms"] - t0 if center else None,
                   degraded_modes=sorted({r["mode"] for r in during}),
                   fallback_ms=fallback["observer_ms"] - t0 if fallback else None,
                   recovery_ms=recovered["observer_ms"] - clear if recovered else None,
                   continuous=continued, baseline_uncertainty=before["uncertainty"],
                   peak_uncertainty=max((r["uncertainty"] for r in during), default=None),
                   workers=worker_summary(during + after))
        observer.record(event="fault_result", result=row)
        results.append(row)

    for worker in ("neural", "predictor"):
        before = observer.ready()
        index = WORKERS.index(worker)
        issued = observer.set(f"kill_{worker}", enabled=True)
        after = observer.sample_for(5, 0.075)
        old_pid = before["p"][index]["pid"]
        ready = next((r for r in after if r["p"][index]["pid"] != old_pid and
                      r["p"][index]["service_ready"]), None)
        valid = next((r for r in after if r["p"][index]["pid"] != old_pid and
                      r["p"][index]["valid_output_restored"] and r["prediction"] and
                      r["tier"].startswith("TIER4") and not r["stale"]), None)
        detected = next((r for r in after if r["p"][index]["restarts"] >
                         before["p"][index]["restarts"]), None)
        unaffected = bool(after) and all(
            r["p"][i]["pid"] == p["pid"] and r["p"][i]["alive"]
            for r in after for i, p in enumerate(before["p"]) if i != index
        )
        fallback = next((r for r in after if r["mode"] == "DEGRADED_PHYSICS_FALLBACK"), None)
        row = dict(name=f"kill_{worker}", pass_=bool(ready and valid and detected and unaffected and
                                                    not any(r["problems"] for r in after)),
                   detection_upper_ms=detected["observer_ms"] - issued if detected else None,
                   fallback_upper_ms=fallback["observer_ms"] - issued if fallback else None,
                   ready_upper_ms=ready["observer_ms"] - issued if ready else None,
                   recovered_upper_ms=valid["observer_ms"] - issued if valid else None,
                   watchdog=valid["p"][index] if valid else None,
                   unrelated_pids_stable=unaffected, workers=worker_summary(after))
        observer.record(event="fault_result", result=row)
        results.append(row)
    return results


def endurance(observer, seconds, period, resource_sample=None):
    observer.ready()
    baseline_errors = observer.observation_errors
    workload_switches = 0
    failed_commands = 0
    workload = (24, 48, 128, 256, 48)
    samples = []
    resources = []
    started = time.monotonic()
    due = started

    def observe_resources():
        if not resource_sample:
            return
        try:
            resources.append(observer.record(event="resource_sample", **resource_sample()))
        except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
            resources.append(observer.record(event="resource_error", detail=str(error)))

    while time.monotonic() - started < seconds:
        if time.monotonic() >= due:
            try:
                observer.set("target_count", count=workload[workload_switches % len(workload)])
            except (OSError, HTTPException, RuntimeError, ValueError) as error:
                failed_commands += 1
                observer.record(event="endurance_command_error", detail=str(error))
            workload_switches += 1
            due += 120
            observe_resources()
        samples.extend(observer.sample_for(min(period, seconds - (time.monotonic() - started)), period))
    observe_resources()
    result = summarize(samples)
    stalled = sum(a["epoch"] == b["epoch"] and (b["tick"] <= a["tick"] or b["seq"] <= a["seq"] or b["sim_s"] <= a["sim_s"])
                  for a, b in zip(samples, samples[1:]))
    changes = {name: sum((a["p"][i]["pid"], a["p"][i]["restarts"]) != (b["p"][i]["pid"], b["p"][i]["restarts"])
                         for a, b in zip(samples, samples[1:])) for i, name in enumerate(WORKERS)}
    supervisor_changes = sum(a["supervisor"] != b["supervisor"] for a, b in zip(samples, samples[1:]))
    resource_errors = sum(row["event"] == "resource_error" for row in resources)
    bytes_observed = [row["data_bytes"] for row in resources if row["event"] == "resource_sample"]
    result.update(wall_elapsed_s=time.monotonic() - started, target_changes=workload_switches,
                  requested_s=seconds, poll_s=period, observation_errors=observer.observation_errors - baseline_errors,
                  failed_commands=failed_commands, stalled_intervals=stalled, worker_identity_changes=changes,
                  supervisor_changes=supervisor_changes, resource_errors=resource_errors,
                  resource_samples=len(bytes_observed),
                  data_growth_bytes=bytes_observed[-1] - bytes_observed[0] if len(bytes_observed) >= 2 else None,
                  peak_data_bytes=max(bytes_observed, default=None))
    result["pass_"] = result.get("pass_", False) and len(samples) >= 0.9 * seconds / period
    result["evidence_complete"] = not (result["observation_errors"] or failed_commands or stalled or
        any(changes.values()) or supervisor_changes or resource_errors)
    observer.record(event="endurance_result", result=result)
    return [result]


def qnx_worker_faults(observer, target, key, *, ssh_prefix=None):
    results = []
    prefix = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
    if key:
        prefix += ["-i", str(key)]
    prefix += ["-c", "aes256-ctr", "-m", "hmac-sha2-256", target]
    script = Path(__file__).with_name("qnx_worker_fault.sh")
    for action, roles in (("pause", ("estimator", "telemetry")), ("exit", ("telemetry", "estimator", "collision"))):
        for role in roles:
            baseline = observer.ready()
            index = WORKERS.index(role)
            pid = baseline["p"][index]["pid"]
            command = f"sh -s -- {baseline['supervisor']} {pid} {role} {action}"
            with script.open("rb") as source, subprocess.Popen((ssh_prefix or prefix) + [command], stdin=source,
                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as handle:
                # The guest prints only after confirming the requested process action.
                started = handle.stdout.readline().decode(errors="replace").strip()
                issued = observer.record(event="os_fault_issued", message=started, role=role,
                                         action=action, pid=pid)["observer_ms"]
                during = observer.sample_for(8, 0.1)
                code = handle.wait(timeout=10)
            latest = during[-1] if during else baseline
            stable_peers = all(s["p"][j]["pid"] == p["pid"] for s in during
                               for j, p in enumerate(baseline["p"]) if j != index)
            after = next((s for s in during if s["observer_ms"] - issued >= 4000 and
                          not s["stale"] and s["prediction"] and s["tick"] > 0 and
                          (s["epoch"] > baseline["epoch"] if role == "telemetry" and action == "exit"
                           else s["tick"] > baseline["tick"])), None)
            if action == "pause":
                detection = next((s for s in during if s["stale"] and not s["trajectory_points"]), None)
                unsafe = [s for s in during if 1700 < s["observer_ms"] - issued < 3800 and
                          (not s["stale"] or s["trajectory_points"] or s["predicted"])]
                passed = bool(detection and after and not unsafe and latest["p"][index]["pid"] == pid)
                detected_ms = detection["observer_ms"] - issued if detection else None
            else:
                changed = next((s for s in during if s["p"][index]["pid"] != pid and
                                s["p"][index]["service_ready"]), None)
                detected_ms = changed["observer_ms"] - issued if changed else None
                passed = bool(changed and after and latest["evaluated"] == baseline["evaluated"])
                unsafe = []
            row = dict(name=f"{role}_{action}", pass_=code == 0 and stable_peers and passed,
                       process_verification=started, fault_exit_code=code, stable_other_worker_pids=stable_peers,
                       detected_upper_ms=detected_ms, stale_contract_failures=len(unsafe),
                       first_failure=unsafe[0] if unsafe else None,
                       recovered_upper_ms=after["observer_ms"] - issued if after else None,
                       worker_observations=worker_summary(during))
            results.append(row)
            observer.record(event="qnx_worker_fault_result", result=row)
    return results
