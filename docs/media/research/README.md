# NEREUS RT research figures

The figures use public host measurements and synthetic datasets. Native QNX results are described separately in the qualification evidence. [Public evidence and commands](../../../validation/PUBLIC_EVIDENCE.md) · [Supplied asset checksums](asset-hashes.json)

| Figure | Source and scope |
| --- | --- |
| [Pipeline latency decomposition](pipeline-latency-decomposition.png) · [SVG](pipeline-latency-decomposition.svg) | Phase II WSL2 Release at 48 contacts. Means in the stacked panels use complete chains joined by epoch, telemetry tick and publication sequence. The handoff residual is the stamped prediction-to-risk interval less the measured collision-worker duration. It includes release and pickup delay plus uninstrumented publication overhead. [Nominal traces and counters](../../../validation/evidence/phase2/wsl-timing-gateway-90/) · [Stress traces and counters](../../../validation/evidence/phase2/wsl-timing-stress/) |
| [Nominal timing](wsl-timing-nominal.png) · [Controlled stress](wsl-timing-stress.png) | Observed traces, empirical tails and worker counters. The stress workload adds predictor work and uses the deployed fast single-seed neural path. The earlier telemetry-to-estimator timing in the stress publication arm is a separate component of the observed improvement. The publication-arm maxima are retained in both figures. |
| [GRIFFITH baselines](griffith-baselines.png) · [Final displacement error](griffith-error-distributions.png) | Frozen public C++ causal inference. In-domain and shifted synthetic test episodes are separate. The baseline figure uses average displacement along the path. The empirical distributions use terminal displacement. Bootstrap intervals use episodes as the resampling unit. [Per-window receipt](../../../validation/evidence/host/griffith-windows.csv.gz) · [Aggregate metrics](../../../validation/evidence/host/griffith-metrics.json) |
| [Uncertainty calibration](griffith-calibration.png) | The original ellipse series is the shipped calibration. The horizon and conditional series describe experimental scales evaluated separately. [Held-out calibration receipt](../../../validation/evidence/phase2/calibration-heldout.json) |
| [Fault detection and recovery](fault-recovery.png) | Phase II WSL2, 256 simulated contacts. Timelines concatenate observation stages. Neural suspension required an external resume and includes both physics fallback and a stale-output interval. [Scenario summaries](../../../validation/evidence/phase2/wsl-fault-256/fault-summary.json) · [Observation samples](../../../validation/evidence/phase2/wsl-fault-256/faults.jsonl) |
| [Mutation retests](mutation-testing.png) | 50 curated mutants included two classified as equivalent. The initial test suite killed 43 of the 48 valid, non-equivalent mutations. The targeted checks killed the five survivors. [Initial run](../../../validation/evidence/phase2/mutation/mutation.json) · [Survivor retest](../../../validation/evidence/phase2/mutation-survivor-retest/mutation.json) |
| [Host reset continuity](host-reset-continuity.png) | Phase II host runs by build and profile. The history build and HTTP-stack retest have distinct cohorts. The original threshold is 10 m. [Evidence index](../../../validation/PUBLIC_EVIDENCE.md#phase-ii-development-evidence) |
| [Constrained planner search](planner-fixed-clock.png) | Phase IV Windows fixture with a controlled injected clock. The recorded clock steps control search completion. They do not measure a hardware slowdown. The failed settings and the Phase III comparison are retained. [Navigation receipt](../../../validation/evidence/phase4/host-navigation.json) |

## Reproduce the timing figures

From the repository root, use Python with NumPy, pandas and Matplotlib 3.10 or later. Set `--out` to an output directory of your choice. The pipeline script validates the joins, counter deltas and reported aggregates before rendering.

```sh
python tools/plot_pipeline_latency.py --out out/research
python tools/plot_wsl_timing.py --out out/research
```

The other supplied figures have inspectable inputs and campaign reproduction commands. Their original plotting scripts were unavailable in the supplied materials. Matplotlib and font versions can affect output pixels. [Full validation report](../../../Validations.md)
