<div align="center">

# NEREUS RT

### Maritime trajectory prediction · Real-time systems · Fault containment

**Six native processes. Hybrid physics–neural prediction. One offline maritime simulator.**

`C++20` · `QNX Neutrino 8.0` · `Linux / WSL2` · `Windows` · `AGPL-3.0`

[Download v1.1.1](https://github.com/imag0/Nereus-RT/releases/tag/v1.1.1) · [Devpost submission](https://devpost.com/software/nereus-rt) · [Demonstration video](https://www.youtube.com/watch?v=P8Og0WxlcsQ) · [Quick start](#quick-start) · [Architecture](#architecture) · [Validation](Validations.md)

</div>

![NEREUS RT tactical maritime simulation with trajectory and encounter overlays](docs/images/ui_tactical.png)

| **67.3%** lower P99 latency | **100M** simulated replay ticks | **3** execution environments |
| :---: | :---: | :---: |
| Phase II, matched WSL2 runs | Phase I, portable-core replay | Windows, WSL2 and native QNX |

NEREUS RT is a standalone maritime simulation and decision-support research prototype. It estimates vessel motion from synthetic sensor observations, predicts future trajectories with uncertainty, and evaluates developing encounters using a risk-adaptive computational pipeline.

The runtime is written in C++20 and runs offline, including its neural inference and browser-based interface. QNX is a first-class execution target, with native message passing, real-time scheduling, process supervision and a diagnostic resource manager.

> **Scope:** Simulation-only research. Phase V was conditionally qualified for the audited simulator profiles that preceded v1.1.0. v1.1.1 adds Windows neural recovery and HELMFISH ECO. [Release validation](Validations.md#v111-release-validation) · [Historical qualification](validation/PUBLIC_EVIDENCE.md) · [Limitations](KNOWN_LIMITATIONS.md)

## What NEREUS does

| Subsystem | Function |
| --- | --- |
| **GRIFFITH** | Hybrid physics–neural trajectories and uncertainty over 15, 30, 60 and 120 s horizons, with out-of-distribution gating. |
| **DO-EKF** | Disturbance-observer extended Kalman filter for motion estimation from synthetic GNSS and radar observations. |
| **Risk-adaptive prediction** | Multiple prediction fidelities and update cadences based on encounter risk. |
| **HELMFISH** | Experimental strategic encounter assessment and simulator-only planning, with COLREG-informed logic. |
| **Fault containment** | Separate inference process, bounded IPC, physics fallback, freshness gating and supervised worker recovery. |
| **Traffic simulation** | Up to 10,000 simulated contacts, with a cap of 256 actively tracked, predicted and assessed contacts. |

## Engineering breakthrough

Independent periodic collision processing introduced a substantial delay between prediction publication and risk output. Bounded polling of new publications reduced that handoff in both measured workload pairs. The summed worker CPU measurements also fell slightly in each pair.

![Matched WSL2 timing decomposition showing a shorter prediction-to-collision handoff and lower end-to-end response latency](docs/media/research/pipeline-latency-decomposition.png)

| Phase II host measurement | Periodic | Publication-driven |
| --- | ---: | ---: |
| Nominal telemetry-to-risk P99 | 106.21 ms | **34.73 ms** |
| Nominal median prediction-to-collision handoff | 79.65 ms | **2.90 ms** |
| Controlled-stress telemetry-to-risk P99 | 99.27 ms | **14.24 ms** |
| Nominal worker CPU (% of one logical core) | 8.16% | 7.91% |
| Controlled-stress worker CPU (% of one logical core) | 8.59% | 8.55% |

The matched Phase II Release runs used Alpine Linux on WSL2 and 48 contacts. Each nominal arm ran for 90 seconds, and each controlled-stress arm ran for 30 seconds. The worker execution-duration counters recorded zero misses in the four runs. End-to-end publication-arm maxima were 134.03 ms nominally and 119.81 ms under stress. Upstream timing also differed under stress. The measurements describe the observed host samples.

[Nominal timing traces](docs/media/research/wsl-timing-nominal.png) · [Controlled-stress timing](docs/media/research/wsl-timing-stress.png) · [Methods and receipts](validation/PUBLIC_EVIDENCE.md)

## Architecture

```mermaid
flowchart TB
    S[Supervisor] -.-> T[Telemetry]
    S -.-> E[Estimator]
    S -.-> P[Predictor]
    S -.-> N[Neural inference]
    S -.-> C[Collision assessment]
    S -.-> D[Diagnostic resource manager]
    T -->|Synthetic observations| E
    T -->|Telemetry snapshot| P
    E -->|Estimated motion| P
    P <-->|Bounded IPC| N
    P -->|Prediction publication| C
    C -->|Risk feedback| P
```

*Logical data flow and supervision. The diagnostic resource manager runs within the QNX supervisor.*

| Process | Responsibility | Configured operation |
| --- | --- | --- |
| `nereus_supervisor` | Shared-memory ownership, watchdog, worker lifecycle, HTTP/SSE | Priority 28 |
| `nereus_telemetry` | Synthetic sensor observations and traffic | 50 Hz · P24 |
| `nereus_estimator` | DO-EKF motion estimation | 50 Hz · P22 |
| `nereus_predictor` | Multi-fidelity prediction, caching and physics fallback | 10 Hz · P20 |
| `nereus_neural` | Standalone C++ GRIFFITH inference | On request · P16 |
| `nereus_collision` | Risk, COLREG assessment and experimental HELMFISH planning | Publication polling with bounded work pacing · P21 |

The QNX backend uses native request/reply IPC, kernel-managed timeouts, shared-memory publications, process supervision, scheduling priorities and a resource manager. Windows and Linux provide their own platform backends. Configured priorities and request budgets are design parameters, not measured worst-case execution guarantees.

[Architecture details](ARCHITECTURE.md) · [QNX integration](docs/QNX_INTEGRATION.md) · [Navigation logic](COLREG_AND_NAVIGATION.md)

## GRIFFITH trajectory prediction

GRIFFITH combines a causal steering forecaster, physics-constrained residual inference, horizon blending, uncertainty estimation and OOD gating. The public model is trained entirely on synthetic episodes and runs directly in C++ without a Python inference runtime.

![GRIFFITH and baseline model average displacement error with episode-bootstrap confidence intervals for in-domain and shifted synthetic data](docs/media/research/griffith-baselines.png)

| Horizon | In-domain mean ADE | Shifted mean ADE |
| ---: | ---: | ---: |
| 15 s | 1.5 m | 8.1 m |
| 30 s | 3.2 m | 13.5 m |
| 60 s | 10.7 m | 30.6 m |
| 120 s | 42.3 m | 84.5 m |

Phase I public C++ causal-inference evaluation: 5,984 held-out windows across 352 synthetic episodes, with no supplied future controls. ADE is average displacement error along the predicted path. Episode-level bootstrap preserves within-episode correlations. These runtime evaluation results are distinct from the original training-side benchmark figures.

The shipped calibration achieved 60.9% coverage at 30 seconds on the shifted synthetic set against a nominal 90% level. The public bundle retains its original calibration. Real-vessel accuracy remains unmeasured.

[Error distributions](docs/media/research/griffith-error-distributions.png) · [Uncertainty calibration](docs/media/research/griffith-calibration.png) · [Training and model reproduction](tools/training/README.md)

## Fault containment and recovery

Loss of neural inference can trigger physics-based fallback. Freshness gates suppress invalid or outdated trajectories; supervised process recovery is tested separately from externally resumed workers.

![WSL fault-injection observations showing nominal, degraded, warmup and stale-output states before and after recovery](docs/media/research/fault-recovery.png)

*Phase II host trials at 256 simulated contacts. The suspended neural worker required external resume. Stage-concatenated observation time is not continuous wall-clock time.*

## Verification and release qualification

The validation campaign progressed from independent numerical references and accelerated replay to native fault injection, defect correction, cross-platform parity and QNX lifecycle hardening. Failed qualification runs and original acceptance thresholds are retained in the evidence.

| Campaign | Reported outcome | Revision / scope |
| --- | --- | --- |
| Differential validation | 1,000,000 cases | Phase I, independent mathematical references |
| Property validation | 1,000,000 evaluations | Phase I, same input population |
| Accelerated replay | 100,000,000 ticks; no failed assertions | Phase I, 1,000,000 seeded portable-core encounters |
| Safety abstraction | 8,064 reachable states; 76,608 transitions to closure | Phase I, finite abstract model only |
| Curated mutation testing | 43/48 initially; all five survivors killed on targeted retest | Phase II, selected non-equivalent mutants |
| Numerical parity | 3,328 fields within predefined tolerances | Phase V, Windows / WSL2 / QNX |
| Deterministic replay | Matching digest across 2 million ticks | Phase V, portable workload |
| Release regression | 11/11 checks per platform | Phase V candidate, Windows / WSL2 / QNX |

Native QNX functional qualification was conducted using native QNX Neutrino 8.0 binaries within VMware. Reported Phase V checks include 100 resource-manager lifecycle trials, 100 full supervisor lifecycle trials, 13 integrated fault scenarios and 20 targeted reset trials, all passing. The Phase IV native reset campaign passed 200/200. These are finite functional checks, not a guarantee of reliability across all workloads.

![Mutation outcomes by source file and initial versus targeted-retest kill rates](docs/media/research/mutation-testing.png)

**Current boundary:** conditional simulator qualification. Constrained planner search failures, elevated contention tails, broader shared-memory concurrency verification and unrestricted qualification remain open. Endurance completion is not claimed; the extended 500-million-tick replay remains gated unless subsequent evidence establishes otherwise.

[Full validation report](Validations.md) · [Public evidence and commands](validation/PUBLIC_EVIDENCE.md) · [Research figure index](docs/media/research/README.md)

## Simulator interface

| Tactical mode | Engineering mode |
| :---: | :---: |
| ![Tactical mode](docs/images/ui_tactical.png) | ![Engineering mode](docs/images/ui_engineering.png) |
| Encounter geometry and projected trajectories | Estimation, runtime state and service diagnostics |
| ![Night experimental mode](docs/images/ui_night_experimental.png) | ![Demonstration mode](docs/images/ui_demonstration.png) |
| Night visualization and experimental avoidance | Offline demonstration walkthrough |

## Quick start

Download the portable [Windows x64 ZIP](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/NEREUS-RT-v1.1.1-windows-x64.zip) or [Linux x64 tarball](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/NEREUS-RT-v1.1.1-linux-x64.tar.gz) and verify it against [SHA256SUMS.txt](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/SHA256SUMS.txt). Extract the entire archive and run `powershell -NoProfile -File .\launch_demo.ps1` on Windows or `./launch_demo.sh` on Linux. Open <http://127.0.0.1:8090/>. The packages include the offline interface and public model files.

v1.1.1 improves Windows neural IPC recovery and starts the simulator in Strategic avoidance with HELMFISH ECO enabled and search profile Auto. Engineering shows the inference mode, planner state and whether ECO is actively reusing a checked plan. [Release notes](RELEASE_NOTES.md) · [ECO configuration](docs/HELMFISH_ECO.md) · [Windows troubleshooting](docs/NEREUS_RT_1.1.1_NEURAL_IPC.md)

To build from source, use a compatible C++20 toolchain. Python supports the optional training, plotting and validation tools. See the [QNX codelab](docs/QNX_CODELAB_TUTORIAL.md) for a guided native setup.

### Windows (MinGW-W64 GCC + Ninja)

```powershell
cmake --preset windows-mingw-release
cmake --build --preset windows-mingw-release -j 8
ctest --preset windows-mingw-release --output-on-failure
powershell -ExecutionPolicy Bypass -File tools\launch_demo.ps1
```

### Linux / WSL2

```sh
sh tools/build_linux.sh
ctest --preset linux-release --output-on-failure
sh tools/launch_demo.sh
```

Open <http://127.0.0.1:8090/> after launching on the host.

### QNX SDP 8.0

Obtain the SDK separately from [QNX](https://www.qnx.com/nc_qdl). Proprietary SDP binaries and boot images are not distributed here.

```sh
source ~/qnx800/qnxsdp-env.sh
cmake --preset qnx8-x86_64-release
cmake --build --preset qnx8-x86_64-release -j 8
```

Stage the public binaries, model assets and visualization on a licensed QNX target as described in the [integration guide](docs/QNX_INTEGRATION.md). Launch the simulator on the target:

```sh
./bin/nereus_supervisor --asset-root . --viz-dir ./visualization --scenario mixed_maritime --targets 24 --http-port 8090 --duration 0
```

Use the target's IP address and port 8090 to access the UI. The integration guide describes the diagnostic device and optional IFS build.

### Reproduce the engineering evidence

```sh
# Configure the appropriate release preset with validation targets enabled.
cmake --preset linux-release -DNEREUS_RT_BUILD_VALIDATION=ON
cmake --build --preset linux-release
ctest --preset linux-release --output-on-failure
```

For exact campaign commands, seeds, environment metadata and source fingerprints, follow [PUBLIC_EVIDENCE.md](validation/PUBLIC_EVIDENCE.md). Native QNX performance receipts remain local under the repository's existing disclosure policy; use a licensed environment to reproduce the measurements.

## Public model assets

| Asset | Description |
| --- | --- |
| [GRIFFITH weights](models/nereus_griffith.nrtw) · [Runtime config](models/griffith_runtime_config.json) | Public synthetic-data-trained model. The dataset contains 1,804 episodes and 30,668 windows across all splits. Its training split contains 1,100 episodes and 18,700 windows. |
| [Open baseline](models/nereus_open_baseline.nrtw) · [Runtime config](models/open_runtime_config.json) | Neutral synthetic reference bundle. |

Confidential thesis weights, empirical DaRUS logs and fitted coefficients, third-party proprietary simulator datasets and proprietary QNX artifacts are excluded. [Training guide](tools/training/README.md) · [Asset generator](tools/generate_open_assets.py)

## Documentation

| Topic | Reference |
| --- | --- |
| Validation and release gates | [Validations.md](Validations.md) · [Public evidence](validation/PUBLIC_EVIDENCE.md) |
| Architecture and navigation | [Architecture](ARCHITECTURE.md) · [COLREG and navigation](COLREG_AND_NAVIGATION.md) |
| Benchmarks and model reproduction | [Benchmark results](BENCHMARK_RESULTS.md) · [Training guide](tools/training/README.md) |
| Native deployment | [QNX integration](docs/QNX_INTEGRATION.md) · [Codelab](docs/QNX_CODELAB_TUTORIAL.md) |
| Release history | [Release notes](RELEASE_NOTES.md) |
| Scope and responsible use | [Known limitations](KNOWN_LIMITATIONS.md) · [Disclaimer](DISCLAIMER.md) · [Security](SECURITY.md) |

## License and scope

Licensed under [GNU Affero General Public License v3.0](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for platform and asset terms.

NEREUS RT is an experimental simulator and research prototype, not a certified marine navigation or collision-avoidance product. All model accuracy evidence is synthetic; it is not intended for live shipboard navigation or control.
