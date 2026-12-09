#!/usr/bin/env python3
"""Generate publication-grade benchmark comparison figures for NEREUS RT.

Reads genuine measured outputs from benchmarks/results_windows.json and
benchmarks/results_linux.json (zero synthetic data; host binaries built natively).
"""
from __future__ import annotations

import json
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


ROOT = pathlib.Path(__file__).resolve().parent.parent
ARTIFACTS = ROOT / "artifacts"


def load_rows(path: pathlib.Path) -> dict[tuple[str, int, bool], dict]:
    data = json.loads(path.read_text(encoding="utf-8"))
    out: dict[tuple[str, int, bool], dict] = {}
    for r in data["results"]:
        key = (r["mode"], int(r["vessel_count"]), bool(r["cpu_contention"]))
        if key not in out:
            out[key] = r
    return out


def main() -> None:
    ARTIFACTS.mkdir(parents=True, exist_ok=True)
    win = load_rows(ROOT / "benchmarks" / "results_windows.json")
    lin = load_rows(ROOT / "benchmarks" / "results_linux.json")

    scenarios = [
        (6, False, "6v"),
        (24, False, "24v"),
        (48, False, "48v"),
        (48, True, "48v\n+stress"),
        (128, False, "128v"),
    ]
    labels = [s[2] for s in scenarios]
    x = np.arange(len(scenarios))
    w = 0.34

    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "axes.edgecolor": "#334155",
        "axes.linewidth": 0.9,
        "grid.color": "#cbd5e1",
        "grid.linestyle": "--",
        "grid.linewidth": 0.6,
    })

    # Figure 1: Latency (Mean & P99) Fixed-Rate vs Risk-Adaptive on Windows and WSL2 Linux
    fig, axes = plt.subplots(1, 2, figsize=(12.6, 5.2), dpi=180, sharey=True)
    panels = [
        ("Windows 11 x86_64 (MinGW Host)", win, axes[0]),
        ("Linux x86_64 WSL2 (POSIX Backend)", lin, axes[1]),
    ]

    for title, dataset, ax in panels:
        fix_mean = [dataset[("fixed_rate", vc, st)]["mean_us"] / 1000.0 for vc, st, _ in scenarios]
        adp_mean = [dataset[("risk_adaptive", vc, st)]["mean_us"] / 1000.0 for vc, st, _ in scenarios]
        fix_p99 = [dataset[("fixed_rate", vc, st)]["p99_us"] / 1000.0 for vc, st, _ in scenarios]
        adp_p99 = [dataset[("risk_adaptive", vc, st)]["p99_us"] / 1000.0 for vc, st, _ in scenarios]

        b1 = ax.bar(x - w / 2, fix_mean, w, label="Fixed-Rate Mean (ms)", color="#64748b", alpha=0.88)
        b2 = ax.bar(x + w / 2, adp_mean, w, label="Risk-Adaptive Mean (ms)", color="#0284c7", alpha=0.92)
        ax.scatter(x - w / 2, fix_p99, color="#0f172a", marker="^", s=48, zorder=5, label="Fixed-Rate P99 (ms)")
        ax.scatter(x + w / 2, adp_p99, color="#dc2626", marker="o", s=46, zorder=5, label="Risk-Adaptive P99 (ms)")

        for i in range(len(scenarios)):
            delta_pct = (adp_mean[i] / fix_mean[i] - 1.0) * 100.0
            ax.annotate(
                f"{delta_pct:+.0f}%",
                xy=(x[i] + w / 2, max(adp_mean[i], adp_p99[i])),
                xytext=(0, 8),
                textcoords="offset points",
                ha="center",
                fontsize=8.5,
                fontweight="bold",
                color="#0369a1" if delta_pct <= 0.0 else "#64748b",
            )
            ax.text(x[i] - w / 2, fix_mean[i] * 0.5, f"{fix_mean[i]:.2f}", ha="center", va="center", fontsize=8, fontweight="bold", color="#ffffff")
            ax.text(x[i] + w / 2, adp_mean[i] * 0.5, f"{adp_mean[i]:.2f}", ha="center", va="center", fontsize=8, fontweight="bold", color="#ffffff")

        ax.set_title(title, fontsize=11, fontweight="bold", color="#0f172a")
        ax.set_xticks(x)
        ax.set_xticklabels(labels, fontsize=9)
        ax.grid(axis="y", alpha=0.7)
        ax.set_ylim(0, 19.0)

    axes[0].set_ylabel("Cycle Latency (ms) [10 Hz Budget = 100 ms]", fontsize=10, fontweight="bold")
    handles, leg_labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, leg_labels, loc="upper center", ncol=4, frameon=True, bbox_to_anchor=(0.5, 0.99), fontsize=8.8)
    fig.suptitle("NEREUS RT Cycle Latency Scaling (120 cycles/config, GRIFFITH_B3_Causal_C4_TCN)", fontsize=12, fontweight="bold", y=1.05)
    fig.tight_layout(rect=[0, 0, 1, 0.92])
    out1 = ARTIFACTS / "latency_scaling_comparison.png"
    fig.savefig(out1, bbox_inches="tight")
    plt.close(fig)

    # Figure 2: Throughput (Hz) & 48-Vessel Tail Distribution (P50 / P95 / P99 / Max)
    fig, (ax_l, ax_r) = plt.subplots(1, 2, figsize=(12.6, 5.2), dpi=180)

    win_fix_hz = [win[("fixed_rate", vc, st)]["throughput_hz"] for vc, st, _ in scenarios]
    win_adp_hz = [win[("risk_adaptive", vc, st)]["throughput_hz"] for vc, st, _ in scenarios]
    lin_fix_hz = [lin[("fixed_rate", vc, st)]["throughput_hz"] for vc, st, _ in scenarios]
    lin_adp_hz = [lin[("risk_adaptive", vc, st)]["throughput_hz"] for vc, st, _ in scenarios]

    ax_l.plot(x, win_adp_hz, "-o", color="#0284c7", lw=2.2, label="Windows Risk-Adaptive (Hz)")
    ax_l.plot(x, lin_adp_hz, "-s", color="#059669", lw=2.2, label="Linux Risk-Adaptive (Hz)")
    ax_l.plot(x, win_fix_hz, "--o", color="#64748b", lw=1.8, label="Windows Fixed-Rate (Hz)")
    ax_l.plot(x, lin_fix_hz, "--s", color="#94a3b8", lw=1.8, label="Linux Fixed-Rate (Hz)")
    ax_l.set_xticks(x)
    ax_l.set_xticklabels(labels, fontsize=9)
    ax_l.set_ylabel("Pipeline Throughput (cycles / s)", fontsize=10, fontweight="bold")
    ax_l.set_title("Sustained Pipeline Throughput vs Fleet Density", fontsize=11, fontweight="bold")
    ax_l.grid(True, alpha=0.7)
    ax_l.legend(fontsize=8.2, loc="upper right")

    tail_metrics = ["p50_us", "p95_us", "p99_us", "max_us"]
    tail_names = ["P50", "P95", "P99", "Max"]
    tx = np.arange(len(tail_metrics))
    w2 = 0.2
    c_win_fix = [win[("fixed_rate", 48, True)][k] / 1000.0 for k in tail_metrics]
    c_win_adp = [win[("risk_adaptive", 48, True)][k] / 1000.0 for k in tail_metrics]
    c_lin_fix = [lin[("fixed_rate", 48, True)][k] / 1000.0 for k in tail_metrics]
    c_lin_adp = [lin[("risk_adaptive", 48, True)][k] / 1000.0 for k in tail_metrics]

    ax_r.bar(tx - 1.5 * w2, c_win_fix, w2, label="Windows Fixed-Rate", color="#64748b")
    ax_r.bar(tx - 0.5 * w2, c_win_adp, w2, label="Windows Risk-Adaptive", color="#0284c7")
    ax_r.bar(tx + 0.5 * w2, c_lin_fix, w2, label="Linux Fixed-Rate", color="#94a3b8")
    ax_r.bar(tx + 1.5 * w2, c_lin_adp, w2, label="Linux Risk-Adaptive", color="#059669")
    ax_r.set_xticks(tx)
    ax_r.set_xticklabels(tail_names, fontsize=9.5)
    ax_r.set_ylabel("Cycle Time (ms)", fontsize=10, fontweight="bold")
    ax_r.set_title("48-Vessel + CPU Contention Tail Latency", fontsize=11, fontweight="bold")
    ax_r.set_ylim(0, 17.0)
    ax_r.grid(axis="y", alpha=0.7)
    ax_r.legend(fontsize=8.0, loc="upper right", ncol=2)

    fig.suptitle("NEREUS RT Throughput & Tail Latency Under 48-Vessel Load + CPU Contention (Zero Misses)", fontsize=12, fontweight="bold", y=1.02)
    fig.tight_layout()
    out2 = ARTIFACTS / "tail_latency_and_throughput.png"
    fig.savefig(out2, bbox_inches="tight")
    plt.close(fig)

    print(f"Wrote {out1} and {out2}")

    # Figure 3: Risk-Adaptive Scheduler Accuracy vs Compute Trade-off
    fig, (ax_c, ax_a) = plt.subplots(1, 2, figsize=(12.2, 4.6), dpi=180)
    vcs = [6, 24, 48, 128]
    vx = np.arange(len(vcs))
    fix_evals = [win[("fixed_rate", vc, False)].get("avg_evals_per_cycle", vc) for vc in vcs]
    adp_evals = [win[("risk_adaptive", vc, False)].get("avg_evals_per_cycle", vc) for vc in vcs]
    crit_d = [win[("risk_adaptive", vc, False)].get("crit_diff_120s_m", 0.0) for vc in vcs]
    all_d = [win[("risk_adaptive", vc, False)].get("all_diff_120s_m", 0.0) for vc in vcs]

    ax_c.bar(vx - 0.18, fix_evals, 0.36, color="#64748b", label="Fixed-rate target evals/cycle")
    ax_c.bar(vx + 0.18, adp_evals, 0.36, color="#0284c7", label="Risk-adaptive target evals/cycle")
    for i in range(len(vcs)):
        ax_c.text(vx[i] + 0.18, adp_evals[i] + 2.5, f"{adp_evals[i]:.1f}", ha="center", fontsize=8.5, fontweight="bold", color="#0369a1")
        ax_c.text(vx[i] - 0.18, fix_evals[i] + 2.5, f"{fix_evals[i]:.0f}", ha="center", fontsize=8.5, color="#475569")
    ax_c.set_xticks(vx)
    ax_c.set_xticklabels([f"{v} vessels" for v in vcs])
    ax_c.set_ylabel("Target model evals / 10 Hz cycle", fontweight="bold")
    ax_c.set_title("Compute Reduction Across Fleet Size", fontweight="bold")
    ax_c.grid(axis="y", alpha=0.7)
    ax_c.legend(fontsize=8.5, loc="upper left")

    ax_a.bar(vx - 0.18, crit_d, 0.36, color="#059669", label="Critical & High-risk delta @ 120s (m)")
    ax_a.bar(vx + 0.18, all_d, 0.36, color="#d97706", label="Fleet-wide Low+Mod+High delta @ 120s (m)")
    for i in range(len(vcs)):
        ax_a.text(vx[i] - 0.18, crit_d[i] + 1.0, f"{crit_d[i]:.2f}m", ha="center", fontsize=8.5, fontweight="bold", color="#047857")
        ax_a.text(vx[i] + 0.18, all_d[i] + 1.0, f"{all_d[i]:.1f}m", ha="center", fontsize=8.5, color="#b45309")
    ax_a.set_xticks(vx)
    ax_a.set_xticklabels([f"{v} vessels" for v in vcs])
    ax_a.set_ylabel("120s Trajectory Delta vs Fixed TIER3 (m)", fontweight="bold")
    ax_a.set_title("Risk-Adaptive Accuracy Preservation (Sub-1m on Threats)", fontweight="bold")
    ax_a.grid(axis="y", alpha=0.7)
    ax_a.legend(fontsize=8.5, loc="upper left")
    fig.suptitle("NEREUS RT Risk-Adaptive Compute vs Prediction Accuracy Trade-off", fontsize=12, fontweight="bold", y=1.02)
    fig.tight_layout()
    out3 = ARTIFACTS / "accuracy_compute_tradeoff.png"
    fig.savefig(out3, bbox_inches="tight")
    plt.close(fig)
    print(f"Wrote {out3}")


if __name__ == "__main__":
    main()
