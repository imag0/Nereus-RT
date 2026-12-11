#!/usr/bin/env python3
"""Exercise the actual Windows workers, named pipe, watchdog and HTTP gateway."""
import argparse
import collections
import csv
import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import time
import urllib.request
import uuid


SOURCE = Path(__file__).resolve().parents[1]
PHYSICS = "TIER3_PHYSICS_IMEX"
HYBRID = "TIER4_HYBRID_V4"


def make_ensemble_fixture(root):
    """Clone the published seed twice to exercise all paths without inventing accuracy data."""
    shutil.copytree(SOURCE / "models", root / "models")
    weights = root / "models/nereus_griffith.nrtw"
    original = weights.read_bytes()
    assert original[:8] == b"NRTW0001"
    count, = struct.unpack_from("<I", original, 8)
    position = 12
    additional = []
    for _ in range(count):
        name_length, = struct.unpack_from("<H", original, position)
        name_end = position + 2 + name_length
        name = original[position + 2:name_end]
        elements, = struct.unpack_from("<I", original, name_end + 17)
        end = name_end + 21 + elements * 4
        if name.startswith((b"enc.", b"res.")):
            for seed in (b"a5_s42.", b"a5_s101."):
                alias = seed + name
                additional.append(struct.pack("<H", len(alias)) + alias + original[name_end:end])
        position = end
    assert position == len(original) and additional
    weights.write_bytes(original[:8] + struct.pack("<I", count + len(additional)) +
                        original[12:] + b"".join(additional))
    cfg = root / "models/griffith_runtime_config.json"
    values = json.loads(cfg.read_bytes())
    for seed in (202, 42, 101):
        values[f"a5_seed{seed}"] = values["a5_open"]
    values["bundle_sha256"] = sha256(weights)
    values["tensor_count"] = count + len(additional)
    cfg.write_text(json.dumps(values), encoding="utf-8")
    manifest = root / "models/griffith_manifest.json"
    manifest.write_text(json.dumps({"config_sha256": sha256(cfg), "bundle_sha256": sha256(weights)}),
                        encoding="utf-8")
    return root


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read_url(port, path, body=None):
    data = None if body is None else json.dumps(body).encode("utf-8")
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", data=data)
    with urllib.request.urlopen(req, timeout=1) as response:
        return response.read()


class Contention:
    """Pin only our test worker and CPU burner to the same logical processor."""
    def __init__(self):
        api = ctypes.windll.kernel32
        api.GetCurrentProcess.restype = ctypes.c_void_p
        api.GetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t),
                                              ctypes.POINTER(ctypes.c_size_t)]
        api.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        api.OpenProcess.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32]
        api.OpenProcess.restype = ctypes.c_void_p
        api.CloseHandle.argtypes = [ctypes.c_void_p]
        self.api = api
        self.burner = None
        self.worker = None
        self.mask = 0

    def start(self, pid):
        self.worker = self.api.OpenProcess(0x0200 | 0x0400, False, pid)
        assert self.worker, "could not open test neural worker"
        own, system = ctypes.c_size_t(), ctypes.c_size_t()
        assert self.api.GetProcessAffinityMask(self.worker, ctypes.byref(own), ctypes.byref(system))
        self.mask = own.value
        possible = own.value & ~3 or own.value
        core = possible & -possible
        assert self.api.SetProcessAffinityMask(self.worker, core)
        self.burner = subprocess.Popen([sys.executable, __file__, "--burn", str(core)],
                                       creationflags=subprocess.ABOVE_NORMAL_PRIORITY_CLASS)

    def stop(self):
        if self.burner:
            self.burner.terminate()
            self.burner.wait(timeout=5)
            self.burner = None
        if self.worker:
            if self.mask:
                self.api.SetProcessAffinityMask(self.worker, self.mask)
            self.api.CloseHandle(self.worker)
            self.worker = None


def burn_cpu(core):
    api = ctypes.windll.kernel32
    api.GetCurrentProcess.restype = ctypes.c_void_p
    api.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
    if not api.SetProcessAffinityMask(api.GetCurrentProcess(), core):
        raise ctypes.WinError()
    while True:
        deadline = time.perf_counter() + 0.020
        while time.perf_counter() < deadline:
            pass
        time.sleep(0.008)


def worker_handles(processes):
    api = ctypes.windll.kernel32
    api.OpenProcess.argtypes = [ctypes.c_uint32, ctypes.c_int, ctypes.c_uint32]
    api.OpenProcess.restype = ctypes.c_void_p
    return [api.OpenProcess(0x00100000, False, p["pid"]) for p in processes]


def verify_workers_reaped(handles):
    api = ctypes.windll.kernel32
    api.WaitForSingleObject.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
    api.CloseHandle.argtypes = [ctypes.c_void_p]
    try:
        assert len(handles) == 5 and all(handles), "packaged launch did not expose all worker handles"
        assert all(api.WaitForSingleObject(handle, 0) == 0 for handle in handles), "worker left running"
    finally:
        for handle in filter(None, handles):
            api.CloseHandle(handle)


def sample(state, seconds):
    own = state["ownship"]
    neural = state.get("neural_diagnostics", {})
    process = next(p for p in state["processes"] if p["name"] == "nereus_neural")
    return {
        "s": round(seconds, 3), "prediction_seq": state["prediction_seq"],
        "collision_seq": state.get("collision_prediction_seq"), "contacts": state["collision_evaluated_count"],
        "tier": own["model_tier"], "model": own["executed_model"], "reason": own["degradation_reason"],
        "valid": own["prediction_valid"], "stale": state["stale_output"],
        "deadline_misses": state["predictor_timing"]["deadline_misses"],
        "prediction_mono_ms": state["prediction_mono_ms"], "pid": process["pid"],
        "restarts": process["restarts"], "recovery_ms": process["last_recovery_ms"], "neural": neural,
    }


def quantile(values, q):
    if not values:
        return None
    rank = (len(values) - 1) * q
    a, b = math.floor(rank), math.ceil(rank)
    return round(values[a] + (values[b] - values[a]) * (rank - a), 3)


def run_case(out, name, binaries, assets, seconds, *, delays=None, action=None, launcher=False):
    with socket.socket() as reserve:
        reserve.bind(("127.0.0.1", 0))
        port = reserve.getsockname()[1]
    trace = out / f"{name}-worker.csv"
    logfile = out / f"{name}.log"
    trace.unlink(missing_ok=True)
    env = dict(os.environ)
    env = {key: value for key, value in env.items() if not key.upper().startswith("NEREUS_RT_TEST_")}
    env.update(NEREUS_RT_NS=f"test_{uuid.uuid4().hex[:12]}",
               NEREUS_RT_NEURAL_TRACE=str(trace), PATH=str(Path(os.environ["SystemRoot"]) / "System32"))
    env.update(delays or {})
    duration = str(math.ceil(seconds) + 1)
    if launcher:
        powershell = Path(os.environ["SystemRoot"]) / "System32/WindowsPowerShell/v1.0/powershell.exe"
        args = [powershell, "-NoProfile", "-File", assets / "launch_demo.ps1",
                "-Port", str(port), "-Duration", duration]
        env.pop("NEREUS_RT_NS")  # Exercise the production namespace default.
    else:
        viz = assets / "visualization" if (assets / "visualization").exists() else SOURCE / "visualization"
        args = [binaries / "nereus_supervisor.exe", "--asset-root", assets, "--viz-dir", viz,
                "--http-port", str(port), "--duration", duration]
    rows = []
    phase_at = None
    contention = Contention() if action == "contention" else None
    handles = []
    with logfile.open("wb") as log:
        proc = subprocess.Popen(args, cwd=tempfile.gettempdir(), env=env, stdout=log, stderr=log)
        start = time.perf_counter()
        try:
            while time.perf_counter() - start < seconds and proc.poll() is None:
                try:
                    state = json.loads(read_url(port, "/api/state"))
                except TimeoutError:
                    continue
                except OSError:
                    time.sleep(0.05)
                    continue
                elapsed = time.perf_counter() - start
                row = sample(state, elapsed)
                rows.append(row)
                if elapsed >= 3 and row["tier"] == HYBRID and phase_at is None:
                    if action == "kill":
                        read_url(port, "/api/fault", {"action": "kill_neural"})
                        phase_at = elapsed
                    if contention:
                        contention.start(row["pid"])
                        phase_at = elapsed
                if contention and contention.burner and elapsed - phase_at >= 4:
                    assert contention.burner.poll() is None, "CPU burner exited early"
                    contention.stop()
                time.sleep(0.035)
            if launcher:
                assert b"NEREUS" in read_url(port, "/")
                assert b"neuralDiagnostics" in read_url(port, "/app.js")
                assert b".neural-path" in read_url(port, "/style.css")
                handles = worker_handles(state["processes"])
        finally:
            if contention:
                contention.stop()
            exit_code = proc.wait(timeout=seconds + 4)
    if launcher:
        verify_workers_reaped(handles)
    assert exit_code == 0, (name, exit_code, logfile)
    assert rows, name
    (out / f"{name}-samples.json").write_text(json.dumps(rows, indent=2), encoding="utf-8")

    trace_rows = []
    if trace.exists():
        with trace.open(newline="") as worker:
            trace_rows = list(csv.DictReader(worker))
    replied = {int(r["seq"]) + 1: r for r in trace_rows if r["reply_ok"] == "1"}
    for row in rows:
        if row["tier"] != HYBRID:
            continue
        served = replied.get(row["prediction_seq"])
        assert served is not None, (name, "no same-cycle neural reply for hybrid prediction", row)
        if row["neural"].get("active_mode") == "THREE_SEED" and row["model"].endswith("Ens3"):
            assert served["fast"] == "0"
    live = [r for r in rows if r["s"] >= 2.5]
    assert live and all(r["contacts"] == 6 and r["valid"] and not r["stale"] for r in live), name
    collision_sequences = sorted({r["collision_seq"] for r in live if r["collision_seq"]})
    if collision_sequences:
        assert collision_sequences[-1] - collision_sequences[0] >= (live[-1]["s"] - live[0]["s"]) * 7
    publication_times = sorted({r["prediction_mono_ms"] for r in live})
    mode_seconds = collections.defaultdict(float)
    for before, after in zip(live, live[1:]):
        mode_seconds[before["model"]] += after["s"] - before["s"]
    inference_ms = sorted((int(r["end_ns"]) - int(r["start_ns"])) / 1e6 for r in trace_rows)
    final = rows[-1]
    result = {
        "samples": len(rows),
        "sampled_tiers": collections.Counter(r["tier"] for r in live),
        "sampled_reasons": collections.Counter(r["reason"] for r in rows),
        "seconds_by_executed_model_after_warmup": {k: round(v, 3) for k, v in mode_seconds.items()},
        "inference_ms": {name: quantile(inference_ms, q) for name, q in (("p50", .50), ("p95", .95), ("p99", .99))},
        "worker_requests": len(trace_rows),
        "worker_replies_dropped": sum(r["reply_ok"] == "0" for r in trace_rows),
        "prediction_deadline_misses": final["deadline_misses"],
        "max_sampled_publication_gap_ms": round(max((b - a for a, b in zip(publication_times, publication_times[1:])), default=0), 2),
        "fresh_six_contact_collision_samples": len(live),
        "collision_publication_span": collision_sequences[-1] - collision_sequences[0] if collision_sequences else None,
        "restarts": final["restarts"],
        "watchdog_recovery_ms": final["recovery_ms"] or None,
        "last_neural": final["neural"],
    }
    print(name, json.dumps(result, ensure_ascii=True), flush=True)
    return rows, result


def require_model(rows, suffix, minimum=5):
    matches = [r for r in rows if r["tier"] == HYBRID and r["model"].endswith(suffix)]
    assert len({r["prediction_seq"] for r in matches}) >= minimum, (suffix, len(matches))


def check_model_failure(rows, state):
    live = [r for r in rows if r["s"] >= 2.5]
    assert all(r["tier"] == PHYSICS and r["reason"] == "NEURAL_MODEL_LOAD_FAILED" and
               r["neural"]["service_state"] == state and not r["neural"]["ready"] for r in live)
    assert rows[-1]["neural"]["last_success_seq"] == 0
    assert rows[-1]["restarts"] == 0
    expected = "Calibrated_Physics_IMEX" if "WEIGHTS" in state else "Default_Physics_IMEX"
    assert all(r["model"] == expected for r in live)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, help="Windows build with NEREUS_RT_BUILD_VALIDATION=ON")
    parser.add_argument("--release", type=Path, help="Extracted production candidate")
    parser.add_argument("--baseline", type=Path, help="Optional extracted v1.1.0")
    parser.add_argument("--out", type=Path, required=True)
    opts = parser.parse_args()
    if not (opts.build or opts.release or opts.baseline):
        parser.error("supply at least one of --build, --release and --baseline")
    out = opts.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    results = {}

    def record(*args, **kwargs):
        case = args[0]
        rows, results[case] = run_case(out, *args, **kwargs)
        return rows

    with tempfile.TemporaryDirectory(prefix="Nereus validation ") as tmp:
        temp = Path(tmp)
        if opts.build:
            binaries = opts.build.resolve()
            fixture = make_ensemble_fixture(temp / "three seed fixture")
            normal = record("three_seed", binaries, fixture, 5)
            require_model(normal, "Ens3")
            assert normal[-1]["neural"]["service_state"] == "READY_THREE_SEED"
            startup = record("delayed_start", binaries, SOURCE, 6, delays={"NEREUS_RT_TEST_NEURAL_START_MS": "3300"})
            assert any(r["reason"] == "NEURAL_SERVICE_STARTING" for r in startup)
            require_model(startup, "C4_TCN")
            slowed = record("slowed_ensemble", binaries, fixture, 9,
                            delays={"NEREUS_RT_TEST_NEURAL_ENSEMBLE_MS": "36"})
            require_model(slowed, "C4_TCN", 20)
            assert slowed[-1]["neural"]["ipc_timeouts"] >= 1
            assert slowed[-1]["neural"]["uncertainty_profile"] == "SINGLE_SEED_UNVALIDATED_FOR_ENSEMBLE"
            assert slowed[-1]["restarts"] == 0 and results["slowed_ensemble"]["worker_replies_dropped"] >= 1
            transient = record("transient_overload", binaries, fixture, 9,
                               delays={"NEREUS_RT_TEST_NEURAL_ENSEMBLE_MS": "36",
                                       "NEREUS_RT_TEST_NEURAL_DELAY_FIRST_ENSEMBLE": "1"})
            require_model([r for r in transient if r["s"] < 6], "C4_TCN")
            require_model([r for r in transient if r["s"] > 7], "Ens3")
            assert transient[-1]["neural"]["reconnections"] >= 1 and transient[-1]["restarts"] == 0
            overload = record("sustained_overload", binaries, SOURCE, 7,
                              delays={"NEREUS_RT_TEST_NEURAL_SINGLE_MS": "72"})
            assert all(r["tier"] != HYBRID for r in overload)
            assert overload[-1]["neural"]["ipc_timeouts"] >= 2 and overload[-1]["neural"]["budget_skips"] >= 5
            assert results["sustained_overload"]["worker_replies_dropped"] >= 2 and overload[-1]["restarts"] == 0
            killed = record("terminated_worker", binaries, SOURCE, 8, action="kill")
            assert any(r["reason"] == "NEURAL_PROCESS_EXITED" for r in killed)
            assert killed[-1]["restarts"] == 1 and killed[-1]["recovery_ms"] < 1600
            require_model([r for r in killed if r["restarts"] == 1], "C4_TCN")
            contended = record("cpu_contention", binaries, fixture, 10, action="contention")
            assert contended[-1]["restarts"] == 0
            assert sum(r["tier"] == HYBRID for r in contended if r["s"] >= 8) >= 5
            for case, filename, mutate, reason in (
                ("missing_weights", "nereus_griffith.nrtw", Path.unlink, "MODEL_WEIGHTS_MISSING_OR_INVALID"),
                ("invalid_weights", "nereus_griffith.nrtw", lambda p: p.write_bytes(b"bad weights"), "MODEL_WEIGHTS_MISSING_OR_INVALID"),
                ("invalid_config", "griffith_runtime_config.json", lambda p: p.write_text("{}"), "MODEL_CONFIG_MISSING_OR_INVALID"),
                ("invalid_manifest", "griffith_manifest.json", lambda p: p.write_text("{"), "MODEL_MANIFEST_INVALID"),
            ):
                assets = temp / case
                shutil.copytree(SOURCE / "models", assets / "models")
                mutate(assets / "models" / filename)
                check_model_failure(record(case, binaries, assets, 4), reason)
        if opts.release:
            package = temp / "portable release \u0141\u8239 \U0001f6a2"
            shutil.copytree(opts.release.resolve(), package)
            manifest = json.loads((package / "BUILD-INFO.json").read_bytes())
            assert all(sha256(package / f) == digest for f, digest in manifest["files_sha256"].items())
            for launch in range(1, 4):
                rows = record(f"package_launch_{launch}", package / "bin", package, 5, launcher=True)
                require_model(rows, "C4_TCN")
                assert rows[-1]["neural"]["weights_path"] == str(package / "models/nereus_griffith.nrtw")
                assert rows[-1]["restarts"] == 0
        if opts.baseline:
            package = opts.baseline.resolve()
            require_model(record("published_v110", package / "bin", package, 5), "C4_TCN")
    (out / "summary.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--burn":
        burn_cpu(int(sys.argv[2]))
    else:
        main()
