#!/usr/bin/env python3
"""Overnight Endurance Test Runner for NEREUS RT (Stability & Fault-Tolerance Stress).

Designed for continuous 8-12 hour unattended validation (configurable via --duration-s or --hours)
with bounded rotating logs, per-process RSS/CPU sampling, numerical integrity monitoring,
fault-recovery timing verification, strict acceptance gates, and summary charts.

IMPORTANT: Do NOT launch an 8-12 hour run automatically unless requested by operator.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import logging
from logging.handlers import RotatingFileHandler
import math
import os
import pathlib
import platform
import subprocess
import sys
import time
import urllib.request
import urllib.error

try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    HAS_MPL = True
except Exception:
    HAS_MPL = False


ROOT = pathlib.Path(__file__).resolve().parent.parent


def http_get_json(url: str, timeout: float = 2.0) -> dict | None:
    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception:
        return None


def http_post_json(url: str, payload: dict, timeout: float = 2.0) -> dict | None:
    try:
        data = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"}, method="POST")
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception:
        return None


def query_nereus_rss_cpu_windows(pids: list[int]) -> tuple[float, float]:
    if not pids:
        return 0.0, 0.0
    try:
        pid_expr = ",".join(str(p) for p in pids if p > 0)
        if not pid_expr:
            return 0.0, 0.0
        cmd = [
            "powershell", "-NoProfile", "-Command",
            f"Get-Process -Id {pid_expr} -ErrorAction SilentlyContinue | "
            f"Measure-Object -Property WorkingSet64,CPU -Sum | "
            f"ForEach-Object {{ $_.Property + '=' + $_.Sum }}"
        ]
        out = subprocess.check_output(cmd, text=True, timeout=3.0)
        ws = 0.0
        cpu = 0.0
        for line in out.splitlines():
            if line.startswith("WorkingSet64="):
                ws = float(line.split("=", 1)[1]) / (1024.0 * 1024.0)
            elif line.startswith("CPU="):
                cpu = float(line.split("=", 1)[1])
        return ws, cpu
    except Exception:
        return 0.0, 0.0


def query_nereus_rss_cpu_posix(pids: list[int]) -> tuple[float, float]:
    total_kb = 0.0
    for pid in pids:
        if pid <= 0:
            continue
        try:
            with open(f"/proc/{pid}/status", "r", encoding="utf-8") as f:
                for line in f:
                    if line.startswith("VmRSS:"):
                        total_kb += float(line.split()[1])
                        break
        except Exception:
            pass
    return total_kb / 1024.0, 0.0


def percentile(vals: list[float], q: float) -> float:
    if not vals:
        return 0.0
    s = sorted(vals)
    idx = min(len(s) - 1, max(0, int(q * (len(s) - 1))))
    return s[idx]


def generate_endurance_charts(samples: list[dict], recoveries: list[dict], prefix: str, out_dir: pathlib.Path) -> list[str]:
    if not HAS_MPL or len(samples) < 2:
        return []
    out_dir.mkdir(parents=True, exist_ok=True)
    ts_min = [s["elapsed_s"] / 60.0 for s in samples]
    p99_ms = [s["p99_us"] / 1000.0 for s in samples]
    p50_ms = [s["p50_us"] / 1000.0 for s in samples]
    rss_mb = [s["rss_mb"] for s in samples]
    du = [abs(s["d_u"]) / 1e3 for s in samples]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.2, 6.2), dpi=160, sharex=True)
    ax1.plot(ts_min, p99_ms, color="#ef4444", lw=1.6, label="Predictor P99 Latency (ms)")
    ax1.plot(ts_min, p50_ms, color="#0284c7", lw=1.4, label="Predictor P50 Latency (ms)")
    ax1.axhline(100.0, color="#64748b", ls="--", lw=1.1, label="10 Hz Cycle Deadline (100 ms)")
    ax1.set_ylabel("Cycle Latency (ms)")
    ax1.set_title(f"NEREUS RT Endurance Telemetry — {prefix.upper()}")
    ax1.grid(True, alpha=0.35)
    ax1.legend(loc="upper right", fontsize=8.5)

    ax2.plot(ts_min, rss_mb, color="#059669", lw=1.7, label="Total Process Group RSS (MB)")
    ax2_r = ax2.twinx()
    ax2_r.plot(ts_min, du, color="#d97706", lw=1.1, alpha=0.75, label="|d_u| Surge DO (kN)")
    ax2.set_xlabel("Elapsed Test Duration (minutes)")
    ax2.set_ylabel("Combined RSS (MB)", color="#059669")
    ax2_r.set_ylabel("|d_u| Surge Estimate (kN)", color="#d97706")
    ax2.grid(True, alpha=0.35)
    for rec in recoveries:
        ax1.axvline(rec["elapsed_s"] / 60.0, color="#7c3aed", ls=":", lw=1.2)

    fig.tight_layout()
    p1 = out_dir / f"{prefix}_timeseries.png"
    fig.savefig(p1, bbox_inches="tight")
    plt.close(fig)
    return [str(p1)]


def main() -> int:
    ap = argparse.ArgumentParser(description="NEREUS RT 8-12h Endurance & Fault-Stress Runner")
    ap.add_argument("--mode", choices=["stability", "stress"], default="stability")
    ap.add_argument("--hours", type=float, default=0.0, help="Duration in hours (e.g. 10.0 for overnight)")
    ap.add_argument("--duration-s", type=int, default=30, help="Explicit duration in seconds (overrides --hours if > 0 when --hours==0)")
    ap.add_argument("--port", type=int, default=8096)
    ap.add_argument("--ns", default="endur")
    ap.add_argument("--sup-exe", default="", help="Optional path to nereus_supervisor binary")
    ap.add_argument("--sample-interval-s", type=float, default=1.0)
    args = ap.parse_args()

    total_sec = int(round(args.hours * 3600.0)) if args.hours > 0.0 else max(10, args.duration_s)

    if args.sup_exe:
        sup_exe = pathlib.Path(args.sup_exe)
    elif os.name == "nt":
        sup_exe = ROOT / "build" / "windows-release" / "nereus_supervisor.exe"
    else:
        sup_exe = ROOT / "build" / "linux-release" / "nereus_supervisor"

    if not sup_exe.exists():
        print(f"ERROR: Supervisor executable not found at {sup_exe}", file=sys.stderr)
        return 2

    bench_dir = ROOT / "benchmarks"
    log_dir = ROOT / "artifacts" / "endurance_logs"
    bench_dir.mkdir(parents=True, exist_ok=True)
    log_dir.mkdir(parents=True, exist_ok=True)

    log_path = log_dir / f"endurance_{args.mode}.log"
    logger = logging.getLogger("nereus_endurance")
    logger.setLevel(logging.INFO)
    handler = RotatingFileHandler(log_path, maxBytes=2 * 1024 * 1024, backupCount=3, encoding="utf-8")
    handler.setFormatter(logging.Formatter("%(asctime)s [%(levelname)s] %(message)s"))
    logger.addHandler(handler)
    logger.addHandler(logging.StreamHandler(sys.stdout))

    logger.info("Starting NEREUS RT endurance run: mode=%s duration=%ds bin=%s", args.mode, total_sec, sup_exe)

    env = os.environ.copy()
    env["NEREUS_RT_NS"] = f"{args.ns}_{os.getpid()}"

    cmd = [
        str(sup_exe),
        "--asset-root", str(ROOT),
        "--viz-dir", str(ROOT / "visualization"),
        "--scenario", "port_approach",
        "--http-port", str(args.port),
        "--targets", "6",
        "--duration", str(total_sec + 8),
    ]
    proc = subprocess.Popen(cmd, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    base_url = f"http://127.0.0.1:{args.port}"

    samples: list[dict] = []
    recoveries: list[dict] = []
    anomalies = {
        "nan_or_inf": 0,
        "ekf_divergence": 0,
        "do_saturation": 0,
        "unexpected_ood_abstain": 0,
        "invalid_predictions": 0,
        "collision_failures": 0,
        "unexpected_crashes": 0,
        "missed_polls": 0,
    }
    injected_fault_windows = 0
    seen_restarts: dict[str, int] = {}
    t0 = time.monotonic()
    last_phase = -1
    unexpected_exit = False

    try:
        # Wait up to 8s for supervisor HTTP gateway
        ready = False
        for _ in range(40):
            st = http_get_json(f"{base_url}/api/state", timeout=1.0)
            if st and st.get("ownship"):
                ready = True
                break
            time.sleep(0.2)

        if not ready:
            logger.error("Supervisor failed to become ready within 8s")
            unexpected_exit = True

        while ready:
            elapsed = time.monotonic() - t0
            if elapsed >= total_sec:
                break
            if proc.poll() is not None:
                logger.error("Supervisor terminated unexpectedly with exit code %s at %.1fs", proc.returncode, elapsed)
                unexpected_exit = True
                break

            # Scheduled phase driver
            if args.mode == "stability":
                scenarios = ["port_approach", "open_sea", "tss_corridor", "crossing_lanes", "turning_circle"]
                phase = int(elapsed // max(8.0, total_sec / 5.0))
                if phase != last_phase:
                    last_phase = phase
                    sc = scenarios[phase % len(scenarios)]
                    http_post_json(f"{base_url}/api/fault", {"action": "set_scenario", "scenario": sc})
                    logger.info("[STABILITY] Switched scenario -> %s at T+%.1fs", sc, elapsed)
            else:
                phase = int(elapsed // max(4.0, total_sec / 8.0))
                if phase != last_phase:
                    last_phase = phase
                    act_idx = phase % 8
                    if act_idx == 0:
                        http_post_json(f"{base_url}/api/fault", {"action": "reset_all"})
                        http_post_json(f"{base_url}/api/fault", {"action": "target_count", "count": 24})
                    elif act_idx == 1:
                        http_post_json(f"{base_url}/api/fault", {"action": "gnss_denied", "enabled": True})
                        injected_fault_windows += 1
                    elif act_idx == 2:
                        http_post_json(f"{base_url}/api/fault", {"action": "gnss_denied", "enabled": False})
                        http_post_json(f"{base_url}/api/fault", {"action": "gnss_corrupted", "enabled": True})
                        injected_fault_windows += 1
                    elif act_idx == 3:
                        http_post_json(f"{base_url}/api/fault", {"action": "gnss_corrupted", "enabled": False})
                        http_post_json(f"{base_url}/api/fault", {"action": "cpu_stress", "enabled": True})
                        http_post_json(f"{base_url}/api/fault", {"action": "target_count", "count": 48})
                    elif act_idx == 4:
                        http_post_json(f"{base_url}/api/fault", {"action": "kill_neural", "enabled": True})
                        injected_fault_windows += 1
                    elif act_idx == 5:
                        http_post_json(f"{base_url}/api/fault", {"action": "cpu_stress", "enabled": False})
                        http_post_json(f"{base_url}/api/fault", {"action": "radar_denied", "enabled": True})
                    elif act_idx == 6:
                        http_post_json(f"{base_url}/api/fault", {"action": "radar_denied", "enabled": False})
                        http_post_json(f"{base_url}/api/fault", {"action": "adaptive_scheduling", "enabled": False})
                    else:
                        http_post_json(f"{base_url}/api/fault", {"action": "adaptive_scheduling", "enabled": True})
                        http_post_json(f"{base_url}/api/fault", {"action": "reset_all"})
                    logger.info("[STRESS] Entered scheduled fault stage %d at T+%.1fs", act_idx, elapsed)

            st = http_get_json(f"{base_url}/api/state", timeout=1.5)
            if not st or not st.get("ownship"):
                anomalies["missed_polls"] += 1
                time.sleep(args.sample_interval_s)
                continue

            own = st["ownship"]
            sh = st.get("sensor_health", {})
            fc = st.get("fault_controls", {})
            tm = st.get("predictor_timing", {})
            procs = st.get("processes", [])

            nums = [own.get("e", 0), own.get("n", 0), own.get("psi", 0), own.get("u", 0), own.get("r", 0), tm.get("p99_us", 0)]
            if any(not math.isfinite(float(v)) for v in nums):
                anomalies["nan_or_inf"] += 1
            if own.get("pos_std_m", 0) > 120.0:
                anomalies["ekf_divergence"] += 1
            if args.mode == "stability" and (sh.get("do_surge_saturated") or sh.get("do_yaw_saturated")):
                anomalies["do_saturation"] += 1
            if args.mode == "stability" and fc.get("scenario_name") in ("open_sea", "straight_cruise") and own.get("ood_abstain") and st.get("sim_time_s", 0) > 5.0:
                anomalies["unexpected_ood_abstain"] += 1
            if st.get("stale_output") and st.get("sim_time_s", 0) > 3.0:
                anomalies["invalid_predictions"] += 1
            if len(st.get("targets", [])) == 0 or st["targets"][0].get("nonlinear_cpa_m") is None:
                anomalies["collision_failures"] += 1

            pids = [int(st.get("supervisor_pid", 0))] + [int(p.get("pid", 0)) for p in procs]
            rss_mb, cpu_s = query_nereus_rss_cpu_windows(pids) if os.name == "nt" else query_nereus_rss_cpu_posix(pids)

            for p in procs:
                nm = p["name"]
                rst = int(p.get("restarts", 0))
                prev_r = seen_restarts.get(nm, 0)
                if rst > prev_r:
                    seen_restarts[nm] = rst
                    if args.mode == "stability":
                        anomalies["unexpected_crashes"] += (rst - prev_r)
                    recoveries.append({
                        "elapsed_s": elapsed,
                        "service": nm,
                        "spawn_ms": p.get("last_spawn_ms", 0.0),
                        "ready_ms": p.get("last_ready_ms", 0.0),
                        "output_recovery_ms": p.get("last_recovery_ms", 0.0),
                    })
                    logger.info("Process restart recorded: %s total=%d spawn=%.1fms ready=%.1fms output=%.1fms",
                                nm, rst, p.get("last_spawn_ms", 0.0), p.get("last_ready_ms", 0.0), p.get("last_recovery_ms", 0.0))

            samples.append({
                "elapsed_s": elapsed,
                "sim_time_s": st.get("sim_time_s", 0.0),
                "cycles": tm.get("cycle_count", 0),
                "misses": tm.get("deadline_misses", 0),
                "p50_us": tm.get("median_us", 0.0),
                "p95_us": tm.get("p95_us", 0.0),
                "p99_us": tm.get("p99_us", 0.0),
                "max_us": tm.get("max_us", 0.0),
                "jitter_us": tm.get("jitter_us", 0.0),
                "d_u": own.get("d_u", 0.0),
                "d_r": own.get("d_r", 0.0),
                "ood_gate": own.get("ood_gate", 0.0),
                "gnss_rej": sh.get("gnss_rejected_count", 0),
                "rss_mb": rss_mb,
                "targets": len(st.get("targets", [])),
            })

            time.sleep(args.sample_interval_s)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()

    elapsed_actual = time.monotonic() - t0
    coverage = elapsed_actual / max(1.0, float(total_sec))
    rss_vals = [s["rss_mb"] for s in samples if s["rss_mb"] > 0]
    rss_start = rss_vals[0] if rss_vals else 0.0
    rss_end = rss_vals[-1] if rss_vals else 0.0
    rss_growth = rss_end - rss_start
    total_cycles = samples[-1]["cycles"] if samples else 0
    total_misses = samples[-1]["misses"] if samples else 0
    max_lat = max((s["max_us"] for s in samples), default=0.0)
    mean_p99 = sum(s["p99_us"] for s in samples) / max(1, len(samples))

    incomplete = unexpected_exit or (coverage < 0.90) or (len(samples) < 5)
    passed = (
        (not incomplete)
        and anomalies["nan_or_inf"] == 0
        and anomalies["ekf_divergence"] == 0
        and anomalies["do_saturation"] == 0
        and anomalies["unexpected_ood_abstain"] == 0
        and anomalies["collision_failures"] == 0
        and anomalies["unexpected_crashes"] == 0
        and total_misses == 0
        and rss_growth < 25.0
    )

    charts = generate_endurance_charts(samples, recoveries, f"endurance_{args.mode}", ROOT / "artifacts")

    summary = {
        "mode": args.mode,
        "platform": platform.platform(),
        "genuine_qnx": False,
        "started_utc": dt.datetime.now(dt.timezone.utc).isoformat(),
        "requested_duration_s": total_sec,
        "actual_duration_s": round(elapsed_actual, 2),
        "coverage_ratio": round(coverage, 3),
        "incomplete_or_aborted": incomplete,
        "accepted_pass": passed,
        "samples_collected": len(samples),
        "total_predictor_cycles": total_cycles,
        "total_deadline_misses": total_misses,
        "mean_p99_us": round(mean_p99, 2),
        "max_observed_us": round(max_lat, 2),
        "rss_start_mb": round(rss_start, 2),
        "rss_end_mb": round(rss_end, 2),
        "rss_growth_mb": round(rss_growth, 2),
        "restarts_observed": sum(seen_restarts.values()),
        "recoveries": recoveries,
        "anomalies": anomalies,
        "charts": charts,
        "samples_tail": samples[-30:],
    }

    res_json = bench_dir / f"endurance_{args.mode}_results.json"
    res_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    md_lines = [
        f"# NEREUS RT Endurance Report — `{args.mode.upper()}` Mode",
        "",
        f"> **Status:** {'**PASS**' if passed else '**FAIL / INCOMPLETE**'} | Platform: `{platform.system()}` (`genuine_qnx=false`)",
        "",
        "## Summary Metrics",
        "",
        "| Metric | Value | Acceptance Gate |",
        "|---|---|---|",
        f"| Requested / Actual Duration | {total_sec}s / {elapsed_actual:.1f}s ({coverage*100:.1f}%) | >= 90% coverage |",
        f"| Total Predictor Cycles | {total_cycles} | Continuous |",
        f"| Deadline Misses (>100 ms) | {total_misses} | == 0 |",
        f"| Mean P99 / Peak Latency | {mean_p99:.1f} us / {max_lat:.1f} us | < 100,000 us |",
        f"| RSS Start / End / Growth | {rss_start:.2f} MB / {rss_end:.2f} MB / {rss_growth:+.2f} MB | Growth < 25 MB |",
        f"| NaN / EKF Div / DO Sat / Unexpected Crash | {anomalies['nan_or_inf']} / {anomalies['ekf_divergence']} / {anomalies['do_saturation']} / {anomalies['unexpected_crashes']} | All == 0 |",
        f"| Process Restarts Recorded | {sum(seen_restarts.values())} | Recovered cleanly |",
        "",
    ]
    if charts:
        for ch in charts:
            rel = pathlib.Path(ch).relative_to(ROOT).as_posix()
            md_lines.append(f"![Endurance Telemetry]({rel})")
            md_lines.append("")

    res_md = bench_dir / f"endurance_{args.mode}_report.md"
    res_md.write_text("\n".join(md_lines), encoding="utf-8")

    logger.info("Endurance run finished: PASS=%s cycles=%d misses=%d rss_growth=%.2fMB -> %s",
                passed, total_cycles, total_misses, rss_growth, res_json)
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
