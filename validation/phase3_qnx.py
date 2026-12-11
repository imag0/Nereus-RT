"""Qualify a staged candidate on a dedicated QNX guest and retain local receipts."""

import argparse
from contextlib import ExitStack, contextmanager
from http.client import HTTPException
import json
from pathlib import Path
import re
import shlex
import subprocess
import time
import urllib.request
import uuid

from live import NEURAL_DOWN, WORKERS, Observation, endurance, faults, qnx_worker_faults
from phase2_pipeline import ROOT, collect_resets, summarize_resets
from timing_summary import summarize as summarize_timing


class Target:
    def __init__(self, args):
        self.args = args
        self.host = args.ssh_target.split("@", 1)[-1]
        self.ssh = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-o", "StrictHostKeyChecking=yes",
                    "-o", f"UserKnownHostsFile={args.known_hosts.resolve()}", "-i", str(args.identity.resolve()),
                    "-c", "aes256-ctr", "-m", "hmac-sha2-256", args.ssh_target]
        actual = self.run("uname -s; uname -n", timeout=10).decode().splitlines()
        if actual != ["QNX", args.hostname]:
            raise RuntimeError(f"target identity mismatch ({actual!r})")
        self.url = f"http://{self.host}:{args.port}"

    def run(self, command, timeout=30, check=True, **streams):
        return subprocess.run(self.ssh + [command], timeout=timeout, check=check,
                              stdout=streams.pop("stdout", subprocess.PIPE), **streams).stdout

    def staged(self, command, **kwargs):
        return self.run(f"cd {shlex.quote(self.args.stage)} && {command}", **kwargs)

    def snapshot(self):
        return self.request("/api/state")

    def request(self, path, body=None):
        data = json.dumps(body).encode() if body is not None else None
        request = urllib.request.Request(self.url + path, data=data, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(request, timeout=4) as response:
            return json.load(response)

    def inject(self, action, **fields):
        result = self.request("/api/fault", {"action": action, **fields})
        if not isinstance(result, dict) or result.get("ok") is not True:
            raise RuntimeError(f"target rejected {action}")
        return result

    @contextmanager
    def service(self, directory, seconds, *, periodic=False, stages=False, resets=False, stress=False):
        phase = self.args.stage.removeprefix("/data/nereus_phase")[0]
        namespace = f"p{phase}_{uuid.uuid4().hex[:8]}"
        remote = f"evidence/{namespace}"
        directory.mkdir(parents=True, exist_ok=False)
        environment = [f"NEREUS_RT_NS={namespace}", f"NEREUS_RT_COLLISION_PERIODIC={int(periodic)}"]
        if resets:
            environment.append(f"NEREUS_RT_EPOCH_TRACE={remote}/predictor-epochs.csv")
        if stages:
            environment.extend((f"NEREUS_RT_NEURAL_TRACE={remote}/service-neural.csv",
                                f"NEREUS_RT_ESTIMATOR_TRACE={remote}/service-estimator.csv"))
        startup = (f"mkdir -p {remote} && ( {' '.join(environment)} bin/nereus_supervisor --asset-root . "
                   f"--viz-dir visualization --scenario port_approach --nav-mode route --targets {self.args.targets} "
                   f"--http-port {self.args.port} --duration {seconds} </dev/null >{remote}/supervisor.txt 2>&1 & "
                   f"echo $! )")
        pid = int(self.staged(startup))
        try:
            end = time.monotonic() + 15
            while time.monotonic() < end:
                try:
                    state = self.snapshot()
                except (OSError, HTTPException):
                    time.sleep(.15)
                    continue
                if state["supervisor_pid"] != pid or not state["genuine_qnx"]:
                    raise RuntimeError("unexpected supervisor or non-native state at the target URL")
                if state["operational_mode"] == "NOMINAL_HYBRID" and state["collision_evaluated_count"]:
                    break
                time.sleep(.15)
            else:
                raise RuntimeError("target failed to reach nominal operation")
            if stress:
                self.inject("cpu_stress", enabled=True)
                time.sleep(2)
            (directory / "deployment.json").write_text(json.dumps({
                "guest": self.args.hostname, "namespace": namespace, "supervisor_pid": pid, "state": state["runtime_platform"],
                "targets": self.args.targets, "periodic": periodic, "stress": stress, "stage_trace": stages,
                "external_load": self.args.external_load}, indent=2) + "\n")
            yield namespace, remote
        finally:
            identity = (f"pidin -p {pid} family | awk '$1 == {pid} && $2 ~ /nereus_supervisor$/ {{print $1}}' | "
                        f"grep -qx {pid}")
            owned_shm = f"/dev/shmem/nereus_rt_{namespace}_state"
            owner_guard = f" && test -e {owned_shm}" if phase == "5" else ""
            self.staged(f"{identity}{owner_guard} && kill -TERM {pid} || true")
            if phase != "5":
                for _ in range(10):
                    try:
                        if self.snapshot()["supervisor_pid"] != pid:
                            break
                    except (OSError, HTTPException, ValueError, KeyError, TypeError):
                        break
                    time.sleep(.2)
            (directory / "supervisor.txt").write_bytes(self.staged(f"cat {remote}/supervisor.txt"))
            if stages:
                for worker in ("neural", "estimator"):
                    name = f"service-{worker}.csv"
                    data = self.staged(f"if test -f {remote}/{name}; then cat {remote}/{name}; fi")
                    if data:
                        (directory / name).write_bytes(data)
            if phase == "5":
                paths = (owned_shm, f"/dev/nereus_rt_{namespace}", f"/dev/name/local/{namespace}_est_svc")
                check = f"if {identity}; then echo supervisor; fi; " + " ".join(
                    f"if test -e {path}; then echo {path}; fi;" for path in paths)
                for _ in range(10):
                    remaining = self.staged(check).decode().splitlines()
                    if not remaining:
                        break
                    time.sleep(.2)
                (directory / "shutdown.json").write_text(json.dumps({"remaining": remaining}) + "\n")
                if remaining:
                    raise RuntimeError(f"native shutdown left deployment resources: {remaining}")


def run_reset(target, args):
    directory = args.out / "reset"
    with target.service(directory, int(args.resets * (args.window + 1) + 35), resets=True) as (_, remote):
        options = argparse.Namespace(out=directory, resets=args.resets, nominal=args.nominal, window=args.window)
        collect_resets(options, target.snapshot, target.inject)
        (directory / "predictor-epochs.csv").write_bytes(target.staged(f"cat {remote}/predictor-epochs.csv"))
        return summarize_resets(options)


def run_timing(target, args):
    ok = True
    arms = ("publication",) if args.external_load else ("periodic", "publication")
    for arm in arms:
        directory = args.out / arm
        with ExitStack() as stack:
            namespace, _ = stack.enter_context(target.service(directory, args.seconds + 40, periodic=arm == "periodic",
                                                             stress=args.stress, stages=args.stages))
            load = None
            if args.external_load:
                logfile = stack.enter_context((directory / "load.txt").open("wb"))
                command = f"cd {shlex.quote(args.stage)} && validation-tools/cpu_load {args.seconds + 5} 1 60"
                load = stack.enter_context(subprocess.Popen(target.ssh + [command], stdout=logfile, stderr=subprocess.STDOUT))
                time.sleep(2)
                if load.poll() is not None:
                    raise RuntimeError("external load ended before capture")
            begin = target.snapshot()
            with (directory / "timing.csv").open("wb") as file:
                target.staged(f"NEREUS_RT_NS={namespace} bin/nereus_validation_timing {args.seconds}",
                              timeout=args.seconds + 12, stdout=file)
            end = target.snapshot()
            if load is not None and (load.poll() is not None or load.wait(timeout=12) != 0):
                raise RuntimeError("external load did not cover the timing interval")
            counters = {}
            for first, last in zip(begin["processes"], end["processes"], strict=True):
                if first["name"] != last["name"]:
                    raise RuntimeError("worker inventory changed during timing")
                counters[last["name"]] = dict(pid=last["pid"], same_pid=first["pid"] == last["pid"],
                    cycles=last["timing"]["cycle_count"] - first["timing"]["cycle_count"],
                    duration_misses=last["timing"]["deadline_misses"] - first["timing"]["deadline_misses"])
            (directory / "counters.json").write_text(json.dumps(counters, indent=2) + "\n")
        ok &= summarize_timing(directory / "timing.csv", directory / "timing.json")
        ok &= all(row["same_pid"] and row["cycles"] > 0 and row["duration_misses"] == 0 for row in counters.values())
    return ok


def run_fault(target, args):
    directory = args.out / "fault"
    with target.service(directory, 220, stages=True) as (namespace, _):
        with (directory / "faults.jsonl").open("w") as trace:
            observer = Observation(target.url, trace)
            results = faults(observer)

            results.extend(qnx_worker_faults(observer, args.ssh_target, args.identity, ssh_prefix=target.ssh))
            baseline = observer.ready()
            index = WORKERS.index("neural")
            pid = baseline["p"][index]["pid"]
            command = (f"cd {shlex.quote(args.stage)} && sh validation/qnx_worker_fault.sh "
                       f"{baseline['supervisor']} {pid} neural pause")
            with subprocess.Popen(target.ssh + [command], stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT) as handle:
                marker = handle.stdout.readline().decode(errors="replace").strip()
                start = observer.record(event="neural_pause", response=marker)["observer_ms"]
                during = observer.sample_for(8, .075)
                status = handle.wait(timeout=10)
            fallback = next((r for r in during if r["validity"] & NEURAL_DOWN and r["prediction"] and
                             r["mode"] == "DEGRADED_PHYSICS_FALLBACK"), None)
            recovery = next((r for r in during if r["observer_ms"] - start >= 4000 and r["prediction"] and
                             r["mode"] == "NOMINAL_HYBRID" and r["evaluated"] == baseline["evaluated"]), None)
            safe = bool(during and all(r["prediction"] and r["trajectory_points"] and not r["stale"] and
                                      not r["problems"] and r["p"][index]["pid"] == pid for r in during))
            row = dict(name="neural_request_timeout_and_resume", pid=pid, evidence=marker,
                       fallback_ms=fallback["observer_ms"] - start if fallback else None,
                       recovery_ms=recovery["observer_ms"] - start if recovery else None,
                       pass_=bool(status == 0 and marker.startswith("paused neural") and fallback and recovery and safe))
            results.append(row)
            observer.record(event="fault_result", result=row)
        with (directory / "ipc-probe.csv").open("wb") as file:
            target.staged(f"NEREUS_RT_NS={namespace} bin/nereus_validation_ipc", stdout=file)
    (directory / "fault-summary.json").write_text(json.dumps(results, indent=2) + "\n")
    return all(row["pass_"] for row in results)


def run_endurance(target, args):
    directory = args.out / "endurance"
    phase5 = args.stage.startswith("/data/nereus_phase5_")

    def resource_sample():
        def inventory():
            state = target.snapshot()
            return {"supervisor": state["supervisor_pid"], **{x["name"]: x["pid"] for x in state["processes"]}}

        before = inventory()
        raw = target.run('pidin -F "%a %d"', timeout=10).decode()
        sizes = {int(pid): int(float(amount) * {"": 1, "K": 1024, "M": 2**20, "G": 2**30}[unit.upper()])
                 for pid, amount, unit in re.findall(r"(?m)^\s*(\d+)\s+(\d+(?:\.\d+)?)([kKmMgG]?)\s*$", raw)}
        if before != inventory() or len(before) != 6 or not all(pid in sizes and pid > 0 for pid in before.values()):
            raise RuntimeError("could not match native data sizes to a stable process inventory")
        by_process = {name: sizes[pid] for name, pid in before.items()}
        return {"data_bytes": sum(by_process.values()), "by_process_data_bytes": by_process}

    with target.service(directory, args.seconds + 180):
        with (directory / "endurance.jsonl").open("w") as trace:
            result = endurance(Observation(target.url, trace), args.seconds, 5,
                               resource_sample if phase5 else None)[0]
    (directory / "endurance-summary.json").write_text(json.dumps(result, indent=2) + "\n")
    return result["pass_"] and (not phase5 or result["evidence_complete"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=("reset", "timing", "fault", "endurance"))
    parser.add_argument("--ssh-target", required=True)
    parser.add_argument("--hostname", required=True)
    parser.add_argument("--identity", type=Path, required=True)
    parser.add_argument("--known-hosts", type=Path, required=True)
    parser.add_argument("--stage", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--port", type=int, default=18103)
    parser.add_argument("--targets", type=int, default=48)
    parser.add_argument("--resets", type=int, default=100)
    parser.add_argument("--nominal", type=int, default=50)
    parser.add_argument("--window", type=float, default=5)
    parser.add_argument("--seconds", type=int, default=90)
    parser.add_argument("--stress", action="store_true")
    parser.add_argument("--stages", action="store_true")
    parser.add_argument("--external-load", action="store_true", help="add bounded external CPU load to the publication timing arm")
    args = parser.parse_args()
    if not re.fullmatch(r"(?:[a-zA-Z0-9_]+@)?[a-zA-Z0-9.\-]+", args.ssh_target):
        parser.error("explicit SSH target required")
    if not re.fullmatch(r"/data/nereus_phase[345]_[a-zA-Z0-9_]+", args.stage):
        parser.error("stage path must identify a dedicated qualification guest directory")
    if not args.out.resolve().is_relative_to(ROOT / "artifacts/scratch"):
        parser.error("native records must be stored under artifacts/scratch")
    if (not 1 <= args.resets <= 1000 or not 0 <= args.nominal <= args.resets or args.window < 3.5
            or not 1 <= args.seconds <= (86400 if args.profile == "endurance" else 3600)
            or not 1 <= args.port <= 65535 or not 6 <= args.targets <= 10000):
        parser.error("invalid trial count, workload or capture duration")
    if args.external_load and (args.profile != "timing" or args.stress or args.seconds > 110):
        parser.error("external load requires a timing capture of at most 110 seconds with the ordinary model path")
    target = Target(args)
    profile = {"reset": run_reset, "timing": run_timing, "fault": run_fault, "endurance": run_endurance}[args.profile]
    return int(not profile(target, args))


if __name__ == "__main__":
    raise SystemExit(main())
