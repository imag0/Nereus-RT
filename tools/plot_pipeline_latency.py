"""Verify Phase II WSL2 receipts and render the pipeline latency figure."""

from dataclasses import dataclass
import json
import argparse
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from matplotlib.legend_handler import HandlerTuple
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FixedLocator, FuncFormatter, NullLocator
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "docs" / "media" / "research"
EVIDENCE = ROOT / "validation" / "evidence" / "phase2"
STEM = "pipeline-latency-decomposition"
TITLE = "Pipeline Latency Decomposition: Periodic vs. Publication-Driven Processing"
CANVAS, PANEL, GRID, EDGE = "#0e1117", "#131720", "#202732", "#3a4354"
TEXT, MUTED = "#e8ecf1", "#a8b2c1"
ARMS = {
    "periodic": ("Periodic", "#f59e0b"),
    "publication": ("Publication-driven", "#38bdf8"),
}
CAMPAIGNS = {
    "Nominal": ("wsl-timing-gateway-90", 90, (106.21, 34.73), 67.3, (8.16, 7.91), 134.03),
    "Controlled stress": ("wsl-timing-stress", 30, (99.27, 14.24), 85.7, (8.59, 8.55), 119.81),
}
TE, EP, PC, EC, TC = (
    "telemetry_to_estimator_ms", "estimator_to_prediction_ms", "prediction_to_risk_ms",
    "estimator_to_risk_ms", "telemetry_to_risk_ms",
)
RESIDUAL, P_WORK, C_WORK = "handoff_residual_ms", "predictor_worker_ms", "collision_worker_ms"
STAGES = (
    (TE, "Telemetry → estimator", "#505d72"),
    (EP, "Estimator → prediction", "#8492a8"),
    (RESIDUAL, "Handoff residual", None),
    (C_WORK, "Collision worker", "#d0d7e3"),
)
DISTRIBUTIONS = (
    (TE, "Telemetry → estimator"),
    (EP, "Estimator → prediction"),
    (PC, "Prediction → collision output"),
    (RESIDUAL, "Handoff residual"),
    (P_WORK, "Predictor worker"),
    (C_WORK, "Collision worker"),
    (TC, "End-to-end"),
)
QUANTILES = {"p50": 0.50, "p90": 0.90, "p95": 0.95, "p99": 0.99, "p999": 0.999}


@dataclass
class Run:
    matched: pd.DataFrame
    samples: dict
    stats: dict
    cpu: float
    misses: int


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def statistics(values):
    require(len(values) and np.isfinite(values).all(), "Missing or non-finite timing samples")
    q = np.quantile(values, list(QUANTILES.values()))
    return dict(samples=len(values), min=np.min(values), max=np.max(values),
                mean=np.mean(values), stddev=np.std(values), **dict(zip(QUANTILES, q)))


def read_run(folder, arm):
    """Match published records and check the same per-metric cohorts as the receipts."""
    name = f"{folder.name}/{arm}"
    events = pd.read_csv(folder / f"{arm}.csv")
    source = ["epoch", "tick"]
    sequence = [*source, "prediction_seq"]
    telemetry = events.loc[events.event == "T", [*source, "mono_ns"]].rename(
        columns={"mono_ns": "telemetry_ns"}
    )
    predictor = events.loc[events.event == "P", [*sequence, "estimator_ns", "mono_ns", "work_us"]]
    predictor = predictor.rename(columns={"mono_ns": "prediction_ns", "work_us": P_WORK})
    collision = events.loc[events.event == "C", [*sequence, "mono_ns", "work_us"]].rename(
        columns={"mono_ns": "collision_ns", "work_us": C_WORK}
    )
    predictor[P_WORK] /= 1000
    collision[C_WORK] /= 1000

    with_telemetry = predictor.merge(telemetry, on=source, validate="many_to_one")
    pairs = collision.merge(predictor, on=sequence, validate="one_to_one")
    matched = pairs.merge(telemetry, on=source, validate="many_to_one")
    collision_with_telemetry = collision.merge(telemetry, on=source, validate="many_to_one")
    require(len(collision_with_telemetry) == len(matched), f"{name}: incomplete end-to-end chain")
    require((predictor.estimator_ns > 0).all(), f"{name}: missing estimator timestamp")

    def interval(frame, earlier, later):
        values = (frame[later].to_numpy() - frame[earlier].to_numpy()) / 1e6
        require((values >= 0).all(), f"{name}: monotonic order violation in {earlier} → {later}")
        return values

    samples = {
        TE: interval(with_telemetry, "telemetry_ns", "estimator_ns"),
        EP: interval(predictor, "estimator_ns", "prediction_ns"),
        PC: interval(pairs, "prediction_ns", "collision_ns"),
        EC: interval(pairs, "estimator_ns", "collision_ns"),
        TC: interval(matched, "telemetry_ns", "collision_ns"),
        P_WORK: predictor[P_WORK].to_numpy(),
        C_WORK: collision[C_WORK].to_numpy(),
    }
    # The worker elapsed duration ends just before the collision output stamp.
    # The remainder includes release/pickup delay and the uninstrumented stamp overhead.
    samples[RESIDUAL] = samples[PC] - pairs[C_WORK].to_numpy()
    require((samples[RESIDUAL] >= 0).all(), f"{name}: worker duration exceeds handoff")
    matched[TE] = interval(matched, "telemetry_ns", "estimator_ns")
    matched[EP] = interval(matched, "estimator_ns", "prediction_ns")
    matched[PC] = interval(matched, "prediction_ns", "collision_ns")
    matched[RESIDUAL] = matched[PC] - matched[C_WORK]
    require(np.allclose(matched[[stage[0] for stage in STAGES]].sum(axis=1), samples[TC]),
            f"{name}: stage durations do not add to end-to-end")

    stats = {key: statistics(values) for key, values in samples.items()}
    receipt = json.loads((folder / f"{arm}-timing.json").read_text(encoding="utf-8"))
    receipts = {key: (key, 1) for key in (TE, EP, PC, EC, TC)}
    receipts.update({P_WORK: ("predictor_work_us", 1000), C_WORK: ("collision_work_us", 1000)})
    for metric, (receipt_key, scale) in receipts.items():
        for key, value in stats[metric].items():
            expected = receipt[receipt_key][key]
            agrees = value == expected if key == "samples" else np.isclose(
                value * scale, expected, rtol=1e-8, atol=1e-8
            )
            require(agrees, f"{name}: {metric} {key} {value} disagrees with receipt {expected}")
    require(len(collision) - len(pairs) == receipt["unmatched_risk_sources"],
            f"{name}: unmatched collision source count differs")
    require(np.count_nonzero(samples[TC] > 100) == receipt["telemetry_matches_above_100_ms"],
            f"{name}: end-to-end exceedance count differs")

    counters = json.loads((folder / f"{arm}-counters.json").read_text(encoding="utf-8"))
    require(len(counters) == 5 and all(c["same_pid"] and c["cycles"] > 0 for c in counters.values()),
            f"{name}: worker counter cohort is incomplete")
    cpu = sum(c["one_core_cpu_pct"] for c in counters.values())
    misses = sum(c["deadline_misses"] for c in counters.values())
    print(f"\n{name}  |  complete chains: {len(matched)}  |  CPU: {cpu:.4f}%  |  misses: {misses}")
    print(f"{'Component (ms)':31s} {'n':>5s} {'Mean':>9s} {'Median':>9s} {'P95':>9s} {'P99':>9s} {'Max':>9s}")
    for key in (TE, EP, PC, RESIDUAL, EC, P_WORK, C_WORK, TC):
        s = stats[key]
        print(f"{key:31s} {s['samples']:5d}" + "".join(
            f"{s[field]:9.3f}" for field in ("mean", "p50", "p95", "p99", "max")
        ))
    return Run(matched, samples, stats, cpu, misses)


def reduction(runs):
    periodic, publication = (runs[arm].stats[TC]["p99"] for arm in ARMS)
    return 100 * (1 - publication / periodic)


def verify_campaigns():
    data = {}
    for campaign, (folder, _, p99, decrease, cpu, outlier) in CAMPAIGNS.items():
        runs = {arm: read_run(EVIDENCE / folder, arm) for arm in ARMS}
        require(tuple(round(run.stats[TC]["p99"], 2) for run in runs.values()) == p99,
                f"{campaign}: published P99 mismatch")
        require(round(reduction(runs), 1) == decrease, f"{campaign}: published reduction mismatch")
        require(tuple(round(run.cpu, 2) for run in runs.values()) == cpu,
                f"{campaign}: published CPU mismatch")
        require(all(run.misses == 0 for run in runs.values()), f"{campaign}: nonzero misses")
        require(round(runs["publication"].stats[TC]["max"], 2) == outlier,
                f"{campaign}: publication maximum mismatch")
        periodic, publication = runs.values()
        stage_drops = {
            key: periodic.matched[key].mean() - publication.matched[key].mean()
            for key, _, _ in STAGES
        }
        print(f"Verified {campaign}: P99 reduction {reduction(runs):.3f}%; "
              f"mean handoff residual reduction {stage_drops[RESIDUAL]:.3f} ms; "
              f"mean telemetry-to-estimator reduction {stage_drops[TE]:.3f} ms")
        data[campaign] = runs
    handoff = tuple(round(run.stats[PC]["p50"], 2) for run in data["Nominal"].values())
    require(handoff == (79.65, 2.90), "Nominal handoff medians differ from the receipts")
    print("All checks passed. Rendering the figure.", flush=True)
    return data


def panel_heading(figure, y, title, detail=None):
    figure.text(0.054, y, title, fontsize=18, weight="bold", va="top")
    if detail:
        figure.text(0.054, y - 0.025, detail, color=MUTED, fontsize=11, va="top")


def style_axis(ax):
    ax.set_axisbelow(True)
    ax.grid(axis="x", color=GRID, linewidth=0.8)
    ax.tick_params(axis="both", length=3)
    ax.tick_params(axis="y", length=0, pad=9)


def plot_stacks(figure, axes, data):
    panel_heading(figure, 0.886, "A. Pipeline timing decomposition",
                  "Additive mean durations over complete matched chains")
    handles = [
        Patch(facecolor=color, edgecolor="none") if color else
        tuple(Patch(facecolor=arm_color, edgecolor="none") for _, arm_color in ARMS.values())
        for _, _, color in STAGES
    ]
    figure.legend(handles, [label for _, label, _ in STAGES],
                  handler_map={tuple: HandlerTuple(ndivide=None, pad=0.16)},
                  loc="center left", bbox_to_anchor=(0.185, 0.827),
                  ncol=4, frameon=False, handlelength=2.1, columnspacing=2, fontsize=11)
    for index, (ax, (campaign, runs)) in enumerate(zip(axes, data.items())):
        for y, (arm, run) in enumerate(runs.items()):
            label, arm_color = ARMS[arm]
            left = 0.0
            for key, _, color in STAGES:
                duration = run.matched[key].mean()
                ax.barh(y, duration, left=left, height=0.48, color=color or arm_color,
                        edgecolor=CANVAS, linewidth=0.65)
                left += duration
            ax.annotate(f"{left:.2f}", (left, y), xytext=(6, 0), textcoords="offset points",
                        va="center", color=arm_color, fontsize=11, weight="bold")
        ax.set_title(f"{campaign} · {CAMPAIGNS[campaign][1]} s per arm", loc="left", pad=8)
        ax.set(xlim=(0, 123), xticks=np.arange(0, 121, 20), ylim=(1.62, -0.62), yticks=[0, 1])
        ax.set_xlabel("Mean elapsed time (ms)")
        ax.set_yticklabels([label for label, _ in ARMS.values()] if index == 0 else [])
        for tick, (_, color) in zip(ax.get_yticklabels(), ARMS.values()):
            tick.set_color(color)
        style_axis(ax)
    nominal = data["Nominal"]
    first, second = (run.stats[PC]["p50"] for run in nominal.values())
    figure.text(0.19, 0.665, f"Nominal median prediction → collision output   {first:.2f} → {second:.2f} ms",
                fontsize=11, color=TEXT)
    stress = data["Controlled stress"]
    before, after = (run.matched[TE].mean() for run in stress.values())
    figure.text(0.60, 0.665, f"Stress mean telemetry → estimator   {before:.2f} → {after:.2f} ms",
                fontsize=11, color=TEXT)


def plot_distributions(figure, axes, data):
    panel_heading(figure, 0.626, "B. Empirical component latencies",
                  "Boxes span the IQR. Whiskers end at the last observations within 1.5× IQR. Circles show outliers.")
    arm_handles = [
        Line2D([], [], color=color, linewidth=3, label=label) for label, color in ARMS.values()
    ]
    marker_handles = [
        Line2D([], [], marker=marker, linestyle="none", color=TEXT, markersize=5.5, label=label)
        for marker, label in (("|", "Median"), ("^", "P95"), ("D", "P99"), ("x", "Observed max"))
    ]
    figure.legend(handles=arm_handles + marker_handles, loc="center left",
                  bbox_to_anchor=(0.185, 0.568), ncol=6, frameon=False, fontsize=10.5)
    positions = np.arange(len(DISTRIBUTIONS))
    for index, (ax, (campaign, runs)) in enumerate(zip(axes, data.items())):
        for (arm, run), delta in zip(runs.items(), (-0.17, 0.17)):
            color = ARMS[arm][1]
            ax.boxplot(
                [run.samples[key] for key, _ in DISTRIBUTIONS], positions=positions + delta,
                orientation="horizontal", widths=0.24, manage_ticks=False, patch_artist=True,
                boxprops={"facecolor": color, "edgecolor": color, "alpha": 0.37},
                whiskerprops={"color": color, "linewidth": 0.8},
                capprops={"color": color, "linewidth": 0.8},
                medianprops={"color": TEXT, "linewidth": 1.5},
                flierprops={"marker": "o", "markersize": 2.3, "markerfacecolor": "none",
                            "markeredgecolor": color, "markeredgewidth": 0.65, "alpha": 0.58},
            )
            for field, marker in (("p95", "^"), ("p99", "D"), ("max", "x")):
                ax.plot([run.stats[key][field] for key, _ in DISTRIBUTIONS], positions + delta,
                        linestyle="none", color=color, marker=marker, markersize=3.8, zorder=4)
        peak = runs["publication"].stats[TC]["max"]
        ax.annotate(f"{peak:.2f} ms", (peak, positions[-1] + 0.17), xytext=(-8, -8),
                    textcoords="offset points", color=ARMS["publication"][1],
                    ha="right", va="top", fontsize=9.5)
        ax.set_title(campaign, loc="left", pad=8)
        ax.set(ylim=(positions[-1] + 0.83, -0.55), xscale="log", xlim=(0.18, 165), yticks=positions)
        ax.set_yticklabels([label for _, label in DISTRIBUTIONS] if index == 0 else [])
        ax.xaxis.set_major_locator(FixedLocator([0.2, 0.5, 1, 2, 5, 10, 20, 50, 100]))
        ax.xaxis.set_major_formatter(FuncFormatter(lambda value, _: f"{value:g}"))
        ax.xaxis.set_minor_locator(NullLocator())
        ax.set_xlabel("Duration (ms, log scale)")
        ax.axhline(positions[-1] - 0.5, color=EDGE, linewidth=0.75)
        style_axis(ax)
        if index == 0:
            ax.get_yticklabels()[2].set_color(TEXT)
            ax.get_yticklabels()[2].set_weight("bold")
            ax.get_yticklabels()[-1].set_color(TEXT)


def plot_outcomes(figure, axes, data):
    panel_heading(figure, 0.255, "C. End-to-end improvement and measured CPU",
                  "Zero recorded worker execution-duration deadline misses across the four runs")
    latency, cpu = axes
    for y, (campaign, runs) in enumerate(data.items()):
        p99 = [run.stats[TC]["p99"] for run in runs.values()]
        latency.plot(p99, [y, y], color="#5e6a7c", linewidth=1.6)
        for (arm, run), delta in zip(runs.items(), (-0.16, 0.16)):
            color = ARMS[arm][1]
            value = run.stats[TC]["p99"]
            latency.scatter(value, y, color=color, s=35, zorder=3)
            latency.annotate(f"{value:.2f}", (value, y), xytext=(0, 8), textcoords="offset points",
                             ha="center", color=color, fontsize=10.5)
            cpu.barh(y + delta, run.cpu, height=0.25, color=color)
            cpu.annotate(f"{run.cpu:.2f}%", (run.cpu, y + delta), xytext=(6, 0),
                         textcoords="offset points", va="center", color=color, fontsize=10.5)
        latency.text(130, y, f"−{reduction(runs):.1f}%", ha="right", va="center",
                     fontsize=11.5, weight="bold", color=TEXT)
    latency.set_title("Telemetry-to-collision P99", loc="left", pad=8)
    cpu.set_title("Total worker CPU utilization", loc="left", pad=8)
    latency.set(xlim=(0, 134), xticks=np.arange(0, 121, 20), xlabel="Latency (ms)")
    cpu.set(xlim=(0, 10.1), xticks=np.arange(0, 11, 2), xlabel="CPU utilization (% of one logical core)")
    for ax in axes:
        ax.set(ylim=(1.52, -0.55), yticks=[0, 1])
        style_axis(ax)
    latency.set_yticklabels(list(data))
    cpu.set_yticklabels([])


def render(data, out):
    plt.rcParams.update({
        "font.family": "DejaVu Sans", "font.size": 11,
        "figure.facecolor": CANVAS, "axes.facecolor": PANEL,
        "text.color": TEXT, "axes.labelcolor": MUTED, "axes.edgecolor": EDGE,
        "axes.spines.top": False, "axes.spines.right": False,
        "axes.titleweight": "bold", "axes.titlesize": 12,
        "xtick.color": MUTED, "ytick.color": MUTED, "svg.fonttype": "path",
    })
    figure = plt.figure(figsize=(16, 13))
    figure.text(0.054, 0.969, TITLE, fontsize=24, weight="bold", va="top")
    figure.text(0.054, 0.918, "NEREUS RT · Phase II · Alpine Linux on WSL2 (x86-64, Release) · 48 contacts",
                fontsize=12, color=MUTED, va="top")

    def pair(bottom, top):
        grid = figure.add_gridspec(1, 2, left=0.19, right=0.955, bottom=bottom, top=top, wspace=0.18)
        return [figure.add_subplot(cell) for cell in grid]

    plot_stacks(figure, pair(0.720, 0.800), data)
    plot_distributions(figure, pair(0.316, 0.538), data)
    plot_outcomes(figure, pair(0.091, 0.185), data)
    figure.text(0.054, 0.026,
                "Handoff residual = prediction-to-collision output interval minus measured collision worker duration.",
                fontsize=10, color=MUTED)
    for extension in ("png", "svg"):
        figure.savefig(out / f"{STEM}.{extension}", dpi=400, metadata={"Title": TITLE})
    plt.close(figure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=OUT)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    render(verify_campaigns(), args.out)
