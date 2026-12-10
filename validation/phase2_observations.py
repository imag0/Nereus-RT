"""Summarize measured service stages and check sampled safety invariants."""

import argparse
import csv
import json
from pathlib import Path

from live import latency, NEURAL_DOWN


def load_csv(path):
    with path.open(newline="") as file:
        rows = csv.DictReader(file)
        return [{key: int(value) for key, value in row.items()} for row in rows
                if list(row.values()) != rows.fieldnames]  # A respawn can append its trace header.


def timing(directory):
    result = {}
    for path in sorted(directory.glob("*-neural.csv")):
        rows = load_csv(path)
        us = lambda a, b: [(r[b] - r[a]) / 1000 for r in rows if 0 < r[a] <= r[b]]
        result[path.name] = dict(rows=len(rows), full_ensemble=sum(not r["fast"] for r in rows),
            plan=sum(r["plan"] for r in rows), request_to_start_us=latency(us("request_ns", "start_ns")),
            relax_us=latency(us("start_ns", "relax_ns")), causal_us=latency(us("relax_ns", "causal_ns")),
            covariance_and_blend_us=latency(us("causal_ns", "covariance_ns")),
            finish_us=latency(us("covariance_ns", "end_ns")), execution_us=latency(us("start_ns", "end_ns")),
            reply_call_us=latency(us("end_ns", "reply_ns")),
            execution_above_30ms=sum(u > 30_000 for u in us("start_ns", "end_ns")),
            reply_completed_after_28ms_from_wire_stamp=sum(u > 28_000 for u in us("request_ns", "reply_ns")),
            reply_failed=sum(not r["reply_ok"] for r in rows))
    for path in sorted(directory.glob("*-estimator.csv")):
        rows = load_csv(path)
        work_us = [(r["work_end_ns"] - r["start_ns"]) / 1000 for r in rows]
        result[path.name] = dict(rows=len(rows), used_shm=sum(r["used_shm"] for r in rows),
            fresh=sum(r["fresh"] for r in rows), fused=sum(r["fused"] for r in rows),
            acquisition_us=latency([(r["input_end_ns"] - r["start_ns"]) / 1000 for r in rows]),
            execution_us=latency(work_us), execution_above_20ms=sum(u > 20_000 for u in work_us))
    return result


def check(path):
    violations = []
    observed = {"samples": 0, "stale": 0, "neural_unavailable": 0, "recovered_hybrid": 0, "no_advisory_authority": 0}
    degraded = False
    with path.open() as file:
        for line_num, line in enumerate(file, 1):
            row = json.loads(line)
            observed["samples"] += 1
            observed["stale"] += int(row["stale"])
            observed["no_advisory_authority"] += int(not row["unauthorized"])
            unavailable = bool(row["validity"] & NEURAL_DOWN)
            observed["neural_unavailable"] += unavailable
            nominal = row["mode"] == "NOMINAL_HYBRID"
            if degraded and nominal and row["prediction"] and not row["stale"]:
                observed["recovered_hybrid"] += 1
                degraded = False
            elif unavailable:
                degraded = True
            if row["stale"] and row["points"]:
                violations.append([line_num, "stale trajectory visible"])
            if row["unauthorized"]:
                violations.append([line_num, "simulation advisory authority gate bypassed"])
            if unavailable and nominal:
                violations.append([line_num, "unavailable neural path selected"])
    return {"observed": observed, "violations": violations,
            "scope": "Sampled HTTP readout predicates only. Internal transitions and unsampled states are outside scope."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--conformance", action="store_true", help="check fault observer samples")
    args = parser.parse_args()
    result = {"timing": timing(args.directory)}
    if args.conformance:
        result["conformance"] = check(args.directory / "faults.jsonl")
    (args.directory / "observation-summary.json").write_text(json.dumps(result, indent=2) + "\n")
    if not result["timing"]:
        return 2
    return int(bool(result.get("conformance", {}).get("violations")))


if __name__ == "__main__":
    raise SystemExit(main())
