"""Join native SHM timing records by published cycle and epoch."""

import argparse
import csv
import json
from pathlib import Path

from live import latency


def summarize(trace, out):
    with trace.open(newline="") as file:
        rows = sorted(csv.DictReader(file), key=lambda row: int(row["mono_ns"]))
    timestamps = {}
    predictions = {}
    intervals, est_to_pred, tele_to_est, pred_to_risk, est_to_risk, pipeline = [], [], [], [], [], []
    pred_work, risk_work = [], []
    previous = None
    risk_sources = set()
    duplicate_risk_sources = 0
    for row in rows:
        epoch, tick, sequence, now, estimator = (
            int(row[key]) for key in ("epoch", "tick", "prediction_seq", "mono_ns", "estimator_ns")
        )
        if row["event"] == "T":
            timestamps[epoch, tick] = now
        elif row["event"] == "P":
            predictions[epoch, sequence] = now, estimator
            pred_work.append(float(row["work_us"]))
            if 0 < estimator <= now:
                est_to_pred.append((now - estimator) / 1e6)
            source = timestamps.get((epoch, tick), 0)
            if 0 < source <= estimator <= now:
                tele_to_est.append((estimator - source) / 1e6)
            if previous and previous[0] == epoch and previous[1] + 1 == sequence:
                intervals.append((now - previous[2]) / 1e6)
            previous = (epoch, sequence, now)
        elif row["event"] == "C":
            risk_work.append(float(row["work_us"]))
            risk_source = (epoch, sequence)
            duplicate_risk_sources += risk_source in risk_sources
            risk_sources.add(risk_source)
            before, estimate = predictions.get((epoch, sequence), (0, 0))
            if 0 < before <= now:
                pred_to_risk.append((now - before) / 1e6)
            if 0 < estimate <= now:
                est_to_risk.append((now - estimate) / 1e6)
            before = timestamps.get((epoch, tick))
            if before and before <= now:
                pipeline.append((now - before) / 1e6)
    report = dict(predictor_interval_ms=latency(intervals),
                  absolute_jitter_ms=latency([abs(value - 100) for value in intervals]),
                  telemetry_to_estimator_ms=latency(tele_to_est),
                  estimator_to_prediction_ms=latency(est_to_pred),
                  estimator_to_risk_ms=latency(est_to_risk),
                  prediction_to_risk_ms=latency(pred_to_risk),
                  telemetry_to_risk_ms=latency(pipeline),
                  telemetry_matches_above_100_ms=sum(x > 100 for x in pipeline) if pipeline else None,
                  predictor_work_us=latency(pred_work), collision_work_us=latency(risk_work),
                  observed_telemetry=len(timestamps), duplicate_risk_sources=duplicate_risk_sources,
                  unconsumed_observed_predictions=len(predictions.keys() - risk_sources),
                  unmatched_risk_sources=len(risk_sources - predictions.keys()))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return bool(intervals and pipeline and pred_to_risk)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    return int(not summarize(args.trace, args.out))


if __name__ == "__main__":
    raise SystemExit(main())
