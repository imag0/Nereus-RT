"""Summarize causal prediction errors and bootstrap whole synthetic episodes."""

import argparse
from collections import defaultdict
import csv
import gzip
import json
import math
from pathlib import Path
import random
import shutil
import statistics


def quantile(values, q):
    ordered = sorted(values)
    i = q * (len(ordered) - 1)
    return ordered[math.floor(i)] + (ordered[math.ceil(i)] - ordered[math.floor(i)]) * (i % 1)


def describe(rows):
    fde = [float(r["fde_m"]) for r in rows]
    return {
        "windows": len(rows), "episodes": len({r["seed"] for r in rows}),
        "ade_m": statistics.fmean(float(r["ade_m"]) for r in rows),
        "trajectory_rmse_m": math.sqrt(statistics.fmean(float(r["path_mse_m2"]) for r in rows)),
        "fde_mean_m": statistics.fmean(fde),
        "fde_rmse_m": math.sqrt(statistics.fmean(x * x for x in fde)),
        "fde_median_m": quantile(fde, .5), "fde_p95_m": quantile(fde, .95),
        "fde_p99_m": quantile(fde, .99), "fde_max_m": max(fde),
    }


def bootstrap(rows, other, seed):
    paired = {(r["seed"], r["t0_s"]): float(r["fde_m"]) for r in other}
    episodes = defaultdict(list)
    for r in rows:
        episodes[r["seed"]].append((float(r["fde_m"]) - paired.pop((r["seed"], r["t0_s"])),
                                    int(float(r["ellipse_distance_sq"]) <= 1)))
    if paired:
        raise ValueError("unmatched CV observations")
    means = [tuple(statistics.fmean(x) for x in zip(*values)) for values in episodes.values()]
    generator = random.Random(seed)
    draws = [list(zip(*generator.choices(means, k=len(means)))) for _ in range(2000)]
    return {
        "replicates": len(draws), "seed": seed,
        "paired_fde_minus_cv_ci95_m": [
            quantile([statistics.fmean(d[0]) for d in draws], q) for q in (.025, .975)
        ],
        "episode_weighted_p3_coverage_ci95": [
            quantile([statistics.fmean(d[1]) for d in draws], q) for q in (.025, .975)
        ],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    groups, segments = defaultdict(list), defaultdict(list)
    with args.csv.open(newline="") as file:
        for r in csv.DictReader(file):
            key = (int(r["split"]), r["model"], int(r["horizon_s"]))
            groups[key].append(r)
            speed = float(r["surge_mps"])
            for kind, value in (("maneuver", r["maneuver"]),
                                ("speed", "below_3" if speed < 3 else "3_to_8" if speed < 8 else "8_plus"),
                                ("gnss_outage_episode", r["gnss_outage"]),
                                ("history", "below_60s" if float(r["history_s"]) < 60 else "60s_plus"),
                                ("wind_observed", r["wind_valid"])):
                segments[(*key, kind, value)].append(r)
    outputs = []
    for (split, model, horizon), rows in sorted(groups.items()):
        row = dict(split=split, model=model, horizon_s=horizon, **describe(rows))
        if model == "GRIFFITH":
            scores = [float(r["ellipse_distance_sq"]) for r in rows]
            row["ellipse_coverage_by_scale"] = {
                str(scale): statistics.fmean(x <= scale ** 2 for x in scores)
                for scale in (.5, .75, 1, 1.25, 1.5)
            }
            row["ood_abstention_fraction"] = statistics.fmean(int(r["ood_abstain"]) for r in rows)
            row["inference_us_median"] = quantile([float(r["inference_us"]) for r in rows], .5)
            row["inference_us_p99"] = quantile([float(r["inference_us"]) for r in rows], .99)
            row["bootstrap"] = bootstrap(rows, groups[(split, "CV", horizon)], 20261210)
            row["worst_fde_windows"] = sorted(rows, key=lambda r: float(r["fde_m"]), reverse=True)[:5]
        outputs.append(row)
    (args.out / "griffith-metrics.json").write_text(json.dumps(outputs, indent=2) + "\n", encoding="utf-8")
    with (args.out / "griffith-segments.csv").open("w", newline="", encoding="utf-8") as file:
        header = ["split", "model", "horizon_s", "segment", "value", *describe(next(iter(groups.values())))]
        writer = csv.DictWriter(file, header)
        writer.writeheader()
        for (split, model, horizon, segment, value), rows in sorted(segments.items()):
            writer.writerow(dict(split=split, model=model, horizon_s=horizon, segment=segment,
                                 value=value, **describe(rows)))
    with args.csv.open("rb") as source, (args.out / "griffith-windows.csv.gz").open("wb") as target:
        with gzip.GzipFile(filename="", mode="wb", fileobj=target, mtime=0) as compressed:
            shutil.copyfileobj(source, compressed)


if __name__ == "__main__":
    main()
