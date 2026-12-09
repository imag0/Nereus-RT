# NEREUS RT System Architecture

## 1. Overview & Design Philosophy

NEREUS RT separates a **zero-external-dependency C++20 maritime mathematical core** (`src/`) from **pluggable real-time OS backends** (`platform/qnx/`, `platform/linux/`, `platform/windows/`).

Why a multi-process microkernel architecture (and why QNX 8.0 fits naturally):
- Monolithic Python/PyTorch prediction pipelines mix GC pauses, neural runtime failures, and sensor ingestion in a single address space.
- Isolating **Telemetry**, **State Estimation**, **Neural Inference**, **Risk-Adaptive Prediction**, **Collision Assessment**, and **Supervisory Watchdog** across distinct OS processes over bounded synchronous IPC and POSIX shared memory guarantees that an inference hang or crash cannot corrupt the DO-EKF or starve collision monitoring.

## 2. Six-Process Service Topology

```text
                  +-------------------------------------------+
                  |         nereus_supervisor (Prio 28)       |
                  |  Watchdog · Respawn · SHM Owner · HTTP UI |
                  |  QNX Resource Manager (/dev/nereus_rt)    |
                  +-----+-------+-------+--------+--------+---+
                        |       |       |        |        |  (PID / Heartbeat / SHM)
     50 Hz (Prio 24)    v       |       |        |        |
  +-------------------+         |       |        |        |
  | nereus_telemetry  |         |       |        |        |
  | GNSS/AIS/Gyro/Log |         |       |        |        |
  | Polar Radar + Sim |         |       |        |        |
  +---------+---------+         |       |        |        |
            | IPC (tele_svc)    |       |        |        |
            v 50 Hz (Prio 22)   |       |        |        |
  +-------------------+         |       |        |        |
  | nereus_estimator  |<--------+       |        |        |
  | 9-State DO-EKF    |                 |        |        |
  | NIS Gate + Radar  |                 |        |        |
  +---------+---------+                 |        |        |
            | IPC (est_svc)             |        |        |
            v 10 Hz (Prio 20)           v        |        |
  +-------------------+  IPC (28ms)  +--+--------+--+     |
  | nereus_predictor  |<============>| nereus_neural|     |
  | Risk-Adaptive     |  neural_svc  | Pure C++20   |     |
  | IMEX SE(2) + MMG  |  (Prio 16)   | .nrtw Engine |     |
  | Tier 0..4 Fallback|              | HetCov + OOD |     |
  +---------+---------+              +--------------+     |
            | Zero-Copy SHM (PredictionBundle)            |
            v 10 Hz (Prio 21)                             |
  +-------------------+                                   |
  | nereus_collision  |<----------------------------------+
  | Lin/NL CPA & TCPA |
  | COLREG + HELMFISH |
  +-------------------+
```

## 3. Core Mathematical & Prediction Pipeline

1. **State Estimation (`src/estimation/ekf_do.cpp`, `radar_associator.cpp`):**
   - 9-state `[E, N, psi, u, v, r, d_u, d_v, d_r]` Disturbance-Observer EKF using dimensionless state scaling (`scale = [1,1,1,1,1,1, 2.5e5, 8e5, 1.2e7]`) to avoid ill-conditioned covariances.
   - Symmetric Joseph-form updates, per-channel freshness TTL (`3.0 s`), monotonic sequence enforcement, Mahalanobis $\chi^2_{0.999}$ NIS gating with 3-sample consecutive regime-shift recovery, and reliability-weighted variance inflation.
   - Velocity disagreement detector comparing GNSS ground velocity against body-rotated Speed Log + Gyrocompass.
   - Coastal polar radar landmark associator (`RadarLandmarkAssociator`) using RACON matching + Mahalanobis gating to maintain bounded error during GNSS denial.

2. **Hybrid Physics & Pure-C++20 `.nrtw` Engine (`src/dynamics/`, `src/inference/`):**
   - **Reference Baselines:** `CV`, exact Lie-group `SE(2)` `CTRV`, and damped `CAcc`.
   - **Calibrated 3-DOF Passive Physics (`TIER3`):** Semi-implicit `IMEX` solver (`solve_spd_3x3`) and exact `SE(2)` exponential pose step (`sinc_cosc`) + DO-EKF disturbance decay.
   - **Traffic 3-DOF Hydrodynamics (`TIER2`):** `MMG`-inspired hull/propeller/rudder/wind RK4 maneuvering integrator (`mmg_rk4_step`).
   - **Pure-C++20 `.nrtw` Engine (`TIER4`):** Parses `NRTW0001` binaries (`src/inference/nrtw_weights.cpp`) with preallocated buffers (zero heap churn inside steady-state inference): dilated 1D TCN steering forecaster (`C4`), 3-seed Port-Hamiltonian residual encoder (`A5`), 5-NN `CausalKNNReferenceGate`, multi-horizon 6-slot blender (`B3`), operational plan-conditional branch (`E4`), and conformalized 37-D heteroscedastic covariance (`HetCov`). Out-of-the-box, [models/nereus_griffith.nrtw](models/nereus_griffith.nrtw) + [models/griffith_runtime_config.json](models/griffith_runtime_config.json) run the independently synthetic-trained **GRIFFITH (`GRIFFITH_B3_Causal_C4_TCN`)** pipeline cleanly across all 6 processes (with [models/nereus_open_baseline.nrtw](models/nereus_open_baseline.nrtw) preserved for neutral synthetic parity); if `nereus_neural` fails, times out (`28 ms`), hits OOD abstention, or omits `--weights`, `nereus_predictor` falls back immediately to `TIER3` passive `SE(2)` `IMEX` physics.

3. **Collision-Risk & Risk-Adaptive Scheduling (`src/collision/`, `src/scheduler/`):**
   - Evaluates linear CV CPA/TCPA, nonlinear `SE(2)` trajectory CPA/TCPA, and analytical radial safety-domain intrusion probability using combined own + target covariances.
   - Assigns `CRITICAL / HIGH / MODERATE / LOW` tiers with 15-cycle demotion hysteresis, 10-cycle (`1 Hz`) anti-starvation floor, and `75 ms` cycle-budget shedding threshold.

## 4. Host vs Target Execution Split

- All real-time estimation, physics, inference, collision scoring, supervision, and HTTP/JSON serving execute in native C++20 processes (`QNX 8.0`, `Linux POSIX`, or `Windows`).
- Only the browser client rendering [visualization/index.html](visualization/index.html) runs externally over HTTP/SSE port `8090`.
