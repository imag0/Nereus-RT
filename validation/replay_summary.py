"""Verify that replay shards form one disjoint prefix and total their outcomes."""

import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--target-scenarios", type=int, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    shards = sorted(
        (json.loads(path.read_text(encoding="utf-8-sig"))
         for path in args.directory.glob("shard-*.json") if path.stat().st_size),
        key=lambda row: row["start"],
    )
    if not shards:
        raise ValueError("no finished shards")
    keys = ("scenarios", "ticks", "assertions", "failed_assertions", "forecast_refreshes",
            "cache_advances", "shed_decisions", "spawned", "despawned", "wall_s")
    totals = dict.fromkeys(keys, 0)
    shifted_digest = 0
    for row in shards:
        if (row["start"] != totals["scenarios"] or row["seed"] != shards[0]["seed"] or
                row["ticks_per_scenario"] != shards[0]["ticks_per_scenario"] or
                row["ticks"] != row["ticks_per_scenario"] * row["scenarios"]):
            raise ValueError("overlapping or incompatible replay shards")
        for key in totals:
            totals[key] += row[key]
        shifted_digest ^= int(row["discrete_digest"], 16)
    status = ("FAIL" if totals["failed_assertions"] else
              "PASS" if totals["scenarios"] == args.target_scenarios else "PARTIAL")
    result = dict(status=status, shards=len(shards), seed=shards[0]["seed"],
                  ticks_per_scenario=shards[0]["ticks_per_scenario"],
                  requested_scenarios=args.target_scenarios, discrete_digest=f"{shifted_digest:x}", **totals)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return int(status != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
