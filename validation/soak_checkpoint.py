"""Summarize elapsed observations from a completed or still-running endurance log."""

import argparse
import json
from pathlib import Path

from live import summarize


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--minimum-span", type=float, default=600)
    args = parser.parse_args()
    samples = []
    errors = 0
    with args.trace.open(encoding="utf-8") as file:
        for line in file:
            if not line.endswith("\n"):
                break
            row = json.loads(line)
            if row["event"] == "sample":
                ready = (row["tier"].startswith("TIER4") and not row["stale"] and row["evaluated"] and
                         all(process["service_ready"] for process in row["p"]))
                if samples or ready:
                    samples.append(row)
            elif row["event"] == "sample_error":
                errors += 1
    result = summarize(samples)
    result["minimum_sample_span_s"] = args.minimum_span
    result["sample_errors"] = errors
    span = result.get("sample_span_s", 0)
    result["checkpoint_status"] = ("PARTIAL" if span < args.minimum_span else
                                   "PASS" if result["pass_"] and not errors else "FAIL")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return int(result["checkpoint_status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
