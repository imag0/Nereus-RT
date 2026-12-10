import argparse
from pathlib import Path
import json

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "validation" / "evidence" / "phase2"
OUTPUT = ROOT / "docs" / "media" / "research"
DPI = 400
CANVAS = "#0e1117"
PANEL = "#131720"
TEXT = "#e8ecf1"
MUTED_TEXT = "#a8b2c1"
BORDER = "#3a4354"
ARMS = {
    "periodic": ("Periodic", "#f59e0b"),
    "publication": ("Publication-triggered", "#38bdf8"),
}
PROFILES = {
    "nominal": ("wsl-timing-gateway-90", "Nominal WSL timing · 90 s, 48 contacts"),
    "stress": ("wsl-timing-stress", "WSL stress timing · extra predictor workload"),
}
PERCENTILES = [50, 95, 99, 100]


def load_timing_run(folder, arm):
    events = pd.read_csv(folder / f"{arm}.csv")
    telemetry = events.loc[events["event"] == "T", ["epoch", "tick", "mono_ns"]]
    telemetry = telemetry.rename(columns={"mono_ns": "telemetry_ns"})
    predictor = events.loc[events["event"] == "P"].sort_values("mono_ns")
    risk = events.loc[events["event"] == "C", ["epoch", "prediction_seq", "mono_ns"]]

    matched = (
        risk.merge(
            predictor[["epoch", "prediction_seq", "tick", "work_us"]],
            on=["epoch", "prediction_seq"],
            validate="many_to_one",
        )
        .merge(telemetry, on=["epoch", "tick"], validate="many_to_one")
        .sort_values("mono_ns")
    )
    matched["elapsed_s"] = (matched["mono_ns"] - matched["telemetry_ns"].min()) / 1e9
    matched["latency_ms"] = (matched["mono_ns"] - matched["telemetry_ns"]) / 1e6
    matched["predictor_work_ms"] = matched["work_us"] / 1e3
    jitter = np.abs(np.diff(predictor["mono_ns"].to_numpy()) / 1e6 - 100.0)
    counters = json.loads((folder / f"{arm}-counters.json").read_text(encoding="utf-8"))
    return matched, jitter, counters


def plot_latency(trace, tail, runs):
    trace.set(title="Observed telemetry-to-risk latency", xlabel="Elapsed time within each run (s)",
              ylabel="Latency (ms)")
    tail.set(title="Telemetry-to-risk latency distribution", xlabel="Latency (ms)",
             ylabel="Observations at or above latency", yscale="log")
    tail.yaxis.set_major_formatter(PercentFormatter(xmax=100, decimals=1))

    for arm, (matched, _, _) in runs.items():
        name, color = ARMS[arm]
        latency = matched["latency_ms"].to_numpy()
        trace.scatter(matched["elapsed_s"], latency, s=6, alpha=0.78,
                      color=color, linewidths=0, label=f"{name} (n={len(latency):,})")

        observations, first_indices = np.unique(np.sort(latency), return_index=True)
        percent_remaining = 100 * (len(latency) - first_indices) / len(latency)
        tail.step(np.r_[0, observations], np.r_[100, percent_remaining],
                  where="pre", color=color, linewidth=1.6,
                  label=f"{name} P99 {np.percentile(latency, 99):.2f} ms")

    publication = runs["publication"][0]
    peak = publication.loc[publication["latency_ms"].idxmax()]
    color = ARMS["publication"][1]
    trace.scatter(peak["elapsed_s"], peak["latency_ms"], facecolors="none",
                  edgecolors=color, s=75, linewidths=1.4, zorder=4)
    peak_on_left = peak["elapsed_s"] < trace.get_xlim()[1] / 2
    trace.annotate(
        f"Publication maximum {peak['latency_ms']:.2f} ms",
        xy=(peak["elapsed_s"], peak["latency_ms"]), xytext=(12 if peak_on_left else -12, -9),
        textcoords="offset points", ha="left" if peak_on_left else "right", va="top",
        color=color, fontsize=9, arrowprops={"arrowstyle": "-", "color": color},
        bbox={"facecolor": PANEL, "edgecolor": "none", "alpha": 0.9, "pad": 2},
    )
    trace.margins(y=0.12)
    trace.set_ylim(bottom=0)
    trace.legend(loc="center right", markerscale=2.2)
    tail.set_xlim(left=0)
    tail.legend(loc="upper center", bbox_to_anchor=(0.50, 0.88))


def plot_percentiles(axis, series, title, ylabel):
    positions = np.arange(len(PERCENTILES))
    for arm, values in series.items():
        name, color = ARMS[arm]
        axis.plot(positions, np.percentile(values, PERCENTILES),
                  marker="o", markersize=4, color=color, label=name)
    axis.set(title=title, ylabel=ylabel, xticks=positions, xticklabels=["P50", "P95", "P99", "Max"])
    axis.set_ylim(bottom=0)


def plot_cpu(axis, runs):
    workers = list(runs["periodic"][2])
    positions = np.arange(len(workers))
    for (arm, (_, _, counters)), offset in zip(runs.items(), (-0.17, 0.17)):
        name, color = ARMS[arm]
        cpu = [counters[worker]["one_core_cpu_pct"] for worker in workers]
        misses = sum(counters[worker]["deadline_misses"] for worker in workers)
        axis.barh(positions + offset, cpu, height=0.30, color=color,
                  label=f"{name} · {sum(cpu):.2f}% total · {misses} misses")

    axis.set(title="CPU utilization and recorded deadline misses",
             xlabel="CPU utilization (% of one logical core)", yticks=positions,
             yticklabels=[worker.removeprefix("nereus_").capitalize() for worker in workers])
    axis.invert_yaxis()
    axis.legend(loc="lower right")


def main():
    parser = argparse.ArgumentParser(description="Plot both Phase II WSL2 timing profiles.")
    parser.add_argument("--out", type=Path, default=OUTPUT)
    args = parser.parse_args()
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 10,
        "figure.facecolor": CANVAS,
        "figure.constrained_layout.w_pad": 0.16,
        "figure.constrained_layout.h_pad": 0.12,
        "text.color": TEXT,
        "axes.facecolor": PANEL,
        "axes.labelcolor": MUTED_TEXT,
        "axes.titleweight": "bold",
        "axes.titlelocation": "left",
        "axes.titlepad": 7,
        "xtick.color": MUTED_TEXT,
        "ytick.color": MUTED_TEXT,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "axes.edgecolor": BORDER,
        "axes.axisbelow": True,
        "axes.grid": True,
        "grid.color": "#202732",
        "legend.facecolor": "#151a25",
        "legend.edgecolor": BORDER,
        "legend.framealpha": 0.95,
        "legend.fontsize": 8.5,
    })
    for profile, (folder, title) in PROFILES.items():
        runs = {arm: load_timing_run(EVIDENCE / folder, arm) for arm in ARMS}
        figure, panels = plt.subplot_mosaic(
            [["trace", "trace"], ["tail", "jitter"], ["work", "cpu"]],
            figsize=(12, 9.6), layout="constrained",
            gridspec_kw={"height_ratios": [1.32, 1, 1]},
        )
        figure.suptitle(title, x=0.075, ha="left", fontsize=20, fontweight="bold")
        plot_latency(panels["trace"], panels["tail"], runs)
        plot_percentiles(
            panels["jitter"], {arm: jitter for arm, (_, jitter, _) in runs.items()},
            "Predictor interval jitter", "Absolute deviation from 100 ms (ms)",
        )
        plot_percentiles(
            panels["work"], {arm: matched["predictor_work_ms"] for arm, (matched, _, _) in runs.items()},
            "Predictor work per matched observation", "Work (ms)",
        )
        plot_cpu(panels["cpu"], runs)
        args.out.mkdir(parents=True, exist_ok=True)
        figure.savefig(args.out / f"wsl-timing-{profile}.png", dpi=DPI)
        plt.close(figure)


if __name__ == "__main__":
    main()
