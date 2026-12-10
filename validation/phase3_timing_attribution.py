"""Attribute joined response-time excursions to their stamped pipeline stages."""

import argparse
from bisect import bisect_right
import csv
import json
from pathlib import Path


def attribute(path, threshold):
    with path.open(newline="") as file:
        rows = sorted(csv.DictReader(file), key=lambda row: int(row["mono_ns"]))
    telemetry = {}
    telemetry_stamps = []
    predictions = {}
    trips = []
    matches = 0
    origin = int(rows[0]["mono_ns"])
    for row in rows:
        epoch, tick, sequence, stamp, estimate = (int(row[k]) for k in
            ("epoch", "tick", "prediction_seq", "mono_ns", "estimator_ns"))
        if row["event"] == "T":
            telemetry[epoch, tick] = stamp
            telemetry_stamps.append((stamp, epoch, tick))
        elif row["event"] == "P":
            predictions[epoch, sequence] = (stamp, estimate, tick, float(row["work_us"]))
        elif row["event"] == "C":
            telemetry_stamp = telemetry.get((epoch, tick))
            prediction = predictions.get((epoch, sequence))
            if telemetry_stamp is None or prediction is None:
                continue
            publication, estimate, estimate_tick, pred_work = prediction
            if not telemetry_stamp <= estimate <= publication <= stamp or estimate_tick != tick:
                continue
            matches += 1
            if (stamp - telemetry_stamp) / 1e6 <= threshold:
                continue
            previous = predictions.get((epoch, sequence - 1))
            i = bisect_right(telemetry_stamps, (publication, epoch, 2**64 - 1)) - 1
            last_tick = telemetry_stamps[i][2] if i >= 0 and telemetry_stamps[i][1] == epoch else None
            trips.append(dict(epoch=epoch, prediction_seq=sequence, source_tick=tick,
                latest_observed_telemetry_tick=last_tick, offset_s=(stamp-origin)/1e9,
                response_ms=(stamp-telemetry_stamp)/1e6, telemetry_to_estimate_ms=(estimate-telemetry_stamp)/1e6,
                estimate_to_prediction_ms=(publication-estimate)/1e6, prediction_to_collision_ms=(stamp-publication)/1e6,
                predictor_execution_ms=pred_work/1000, collision_execution_ms=float(row["work_us"])/1000,
                reused_preceding_estimate=bool(previous and previous[1:3] == (estimate, tick))))
    return {"complete_matches": matches, "threshold_ms": threshold, "above_threshold": trips}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path, nargs="+")
    parser.add_argument("--threshold-ms", type=float, default=100)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    report = {path.parent.name + "/" + path.name: attribute(path, args.threshold_ms) for path in args.trace}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n")
    return int(any(not row["complete_matches"] for row in report.values()))


if __name__ == "__main__":
    raise SystemExit(main())
