"""Fit and evaluate ellipse scale on disjoint GRIFFITH episode partitions."""

import argparse
from collections import defaultdict
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import random
from statistics import median


HORIZONS = (15, 30, 60, 120)
CONFIDENCE = .90
CHI2 = -2 * math.log1p(-CONFIDENCE)
SEED = 20261210
MAX_SCALE = 1.75
MIN_SCALE = .75
MIN_STRATUM_EPISODES = 30


def sha256(path):
    digest = hashlib.sha256()
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rb") as file:
        for block in iter(lambda: file.read(1 << 20), b""):
            digest.update(block)
    return digest.hexdigest()


def read_windows(path, splits):
    samples = []
    seen = set()
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="") as file:
        for row in csv.DictReader(file):
            if row["model"] != "GRIFFITH":
                continue
            sample = {key: int(row[key]) for key in ("split", "seed", "maneuver", "horizon_s",
                                                    "ood_abstain", "gnss_outage", "wind_valid")}
            for key in ("ellipse_distance_sq", "ellipse_area_m2", "ood_gate", "history_s", "t0_s", "inference_us"):
                sample[key] = float(row[key])
            window = tuple(sample[k] for k in ("seed", "t0_s", "horizon_s"))
            if (sample["split"] not in splits or sample["horizon_s"] not in HORIZONS or window in seen
                    or not all(math.isfinite(x) for x in sample.values())
                    or sample["ellipse_area_m2"] <= 0 or sample["ellipse_distance_sq"] < 0):
                raise ValueError(f"invalid or repeated held-out ellipse {window}")
            seen.add(window)
            samples.append(sample)
    if {r["split"] for r in samples} != set(splits):
        raise ValueError(f"missing evaluation partition from {splits}")
    return samples


def quality(row):
    # Restrict the calibration lookup to information available at forecast time.
    return "short_history" if row["history_s"] < 60 else "established_history"


def stratum(row):
    return ("low_gate" if row["ood_gate"] < .8 else "high_gate") + "/" + quality(row)


def fitted_scale(rows):
    radii = sorted(math.sqrt(r["ellipse_distance_sq"]) for r in rows)
    return min(MAX_SCALE, max(MIN_SCALE, radii[math.ceil(CONFIDENCE * len(radii)) - 1]))


def fit(path):
    rows = read_windows(path, (2,))
    horizon_scales = {}
    conditional_scales = {}
    for horizon in HORIZONS:
        subset = [r for r in rows if r["horizon_s"] == horizon]
        horizon_scales[str(horizon)] = fitted_scale(subset)
        groups = defaultdict(list)
        for row in subset:
            groups[stratum(row)].append(row)
        conditional_scales[str(horizon)] = {
            key: {"episodes": len({r["seed"] for r in data}),
                  "scale": fitted_scale(data) if len({r["seed"] for r in data}) >= MIN_STRATUM_EPISODES
                  else horizon_scales[str(horizon)]} for key, data in groups.items()
        }
    return {"calibration_replay_sha256": sha256(path), "episode_seeds": sorted({r["seed"] for r in rows}),
            "windows": len(rows) // len(HORIZONS), "confidence": CONFIDENCE,
            "axis_scale_bounds": [MIN_SCALE, MAX_SCALE], "min_stratum_episodes": MIN_STRATUM_EPISODES,
            "horizon_axis_scale": horizon_scales, "conditional_axis_scale": conditional_scales}


def scores(rows, frozen, profile, resamples):
    episode_hits = defaultdict(lambda: [0, 0])
    areas = []
    area_ratios = []
    nll = 0.0
    for row in rows:
        horizon = str(row["horizon_s"])
        scale = 1.0 if profile == "original" else frozen["horizon_axis_scale"][horizon]
        if profile == "conditional":
            scale = frozen["conditional_axis_scale"][horizon].get(stratum(row), {"scale": scale})["scale"]
        sq_scale = scale * scale
        radius_sq = row["ellipse_distance_sq"] / sq_scale
        area = row["ellipse_area_m2"] * sq_scale
        episode = episode_hits[row["seed"]]
        episode[0] += radius_sq <= 1.0
        episode[1] += 1
        areas.append(area)
        area_ratios.append(sq_scale)
        # Two-dimensional Gaussian implied by the declared 90% ellipse.
        nll += math.log(2 * area / CHI2) + .5 * CHI2 * radius_sq
    rng = random.Random(SEED)
    episodes = list(episode_hits.values())
    ratios = []
    for _ in range(resamples):
        sample = rng.choices(episodes, k=len(episodes))
        ratios.append(sum(x[0] for x in sample) / sum(x[1] for x in sample))
    ratios.sort()
    return {"windows": len(rows), "episodes": len(episodes),
            "coverage": sum(x[0] for x in episodes) / len(rows),
            "episode_bootstrap_95": [ratios[int(.025 * resamples)], ratios[min(resamples - 1, int(.975 * resamples))]],
            "median_area_m2": median(areas), "median_area_ratio": median(area_ratios),
            "mean_gaussian_nll": nll / len(rows),
            "abstentions": sum(row["ood_abstain"] for row in rows),
            "median_recorded_inference_us": median(row["inference_us"] for row in rows)}


def evaluate(path, frozen_path, resamples):
    frozen = json.loads(frozen_path.read_text())
    rows = read_windows(path, (3, 4))
    seeds = {row["seed"] for row in rows}
    if seeds.intersection(frozen["episode_seeds"]):
        raise ValueError("episode seed overlap between calibration and evaluation")
    groups = defaultdict(list)
    for row in rows:
        key = f'{row["split"]}/{row["horizon_s"]}'
        for suffix in ("overall", f'maneuver={row["maneuver"]}', quality(row), stratum(row),
                       f'gnss_outage={row["gnss_outage"]}', f'wind_valid={row["wind_valid"]}'):
            groups[f"{key}/{suffix}"].append(row)
    return {"frozen_sha256": sha256(frozen_path), "evaluation_replay_sha256": sha256(path),
            "confidence": CONFIDENCE, "windows": len(rows) // len(HORIZONS), "episodes": len(seeds),
            "bootstrap_seed": SEED, "bootstrap_resamples": resamples,
            "results": {key: {profile: scores(group, frozen, profile, resamples) for profile in
                              ("original", "horizon", "conditional")} for key, group in sorted(groups.items())}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for action in ("fit", "evaluate"):
        command = sub.add_parser(action)
        command.add_argument("replay", type=Path)
        command.add_argument("--out", required=True, type=Path)
        if action == "evaluate":
            command.add_argument("--frozen", required=True, type=Path)
            command.add_argument("--resamples", type=int, default=1000)
    args = parser.parse_args()
    if args.action == "evaluate" and args.resamples < 100:
        parser.error("at least 100 episode bootstrap draws are required")
    report = fit(args.replay) if args.action == "fit" else evaluate(args.replay, args.frozen, args.resamples)
    with args.out.open("x", encoding="utf-8") as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write("\n")


if __name__ == "__main__":
    main()
