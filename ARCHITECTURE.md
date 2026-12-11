# NEREUS RT System Architecture

## 1. Overview & Design Philosophy

NEREUS RT separates a **C++20 maritime mathematical core** (`src/`) from **pluggable real-time OS backends** (`platform/qnx/`, `platform/linux/`, `platform/windows/`).

Why a multi-process microkernel architecture (and why QNX 8.0 fits naturally):
- Monolithic Python/PyTorch prediction pipelines mix GC pauses, neural runtime failures, and sensor ingestion in a single address space.
- Separate processes isolate worker exits and private memory. Service IPC budgets, shared-data freshness checks, and periodic supervision limit how faults propagate in the tested scenarios. CPU contention and shared-memory concurrency remain part of the validation scope. [Candidate evidence](Validations.md)

## 2. Six-Process Service Topology

Telemetry publishes observations through shared memory. The estimator reads that publication first and can request telemetry over IPC. The predictor reads telemetry in shared memory and requests estimated state and, when needed, neural inference through native messages. Collision polls for new prediction generations, feeds risk results back to prediction, and makes simulator-only plan proposals available to telemetry. The supervisor owns the shared region and hosts the QNX resource manager, which reads the predictor's diagnostic slot. [Logical data flow](README.md#architecture) · [Service entry points](src/services/)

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
   - **Pure-C++20 `.nrtw` Engine (`TIER4`):** Parses `NRTW0001` binaries (`src/inference/nrtw_weights.cpp`) with reusable work buffers: dilated 1D TCN steering forecaster (`C4`), 3-seed Port-Hamiltonian residual encoder (`A5`), 5-NN `CausalKNNReferenceGate`, multi-horizon 6-slot blender (`B3`), operational plan-conditional branch (`E4`), and conformalized 37-D heteroscedastic covariance (`HetCov`). Out-of-the-box, [models/nereus_griffith.nrtw](models/nereus_griffith.nrtw) + [models/griffith_runtime_config.json](models/griffith_runtime_config.json) run the independently synthetic-trained **GRIFFITH (`GRIFFITH_B3_Causal_C4_TCN`)** pipeline cleanly across all 6 processes (with [models/nereus_open_baseline.nrtw](models/nereus_open_baseline.nrtw) preserved for neutral synthetic parity); if `nereus_neural` fails, times out (`28 ms`), hits OOD abstention, or omits `--weights`, `nereus_predictor` falls back immediately to `TIER3` passive `SE(2)` `IMEX` physics.

3. **Collision-Risk & Risk-Adaptive Scheduling (`src/collision/`, `src/scheduler/`):**
   - Evaluates linear CV CPA/TCPA, nonlinear `SE(2)` trajectory CPA/TCPA, and analytical radial safety-domain intrusion probability using combined own + target covariances.
   - Assigns `CRITICAL / HIGH / MODERATE / LOW` tiers with 15-cycle demotion hysteresis, 10-cycle (`1 Hz`) anti-starvation floor, and `75 ms` cycle-budget shedding threshold.

## 4. Host vs Target Execution Split

- All real-time estimation, physics, inference, collision scoring, supervision, and HTTP/JSON serving execute in native C++20 processes (`QNX 8.0`, `Linux POSIX`, or `Windows`).
- Only the browser client rendering [visualization/index.html](visualization/index.html) runs externally over HTTP/SSE port `8090`.

## v1.1.1 runtime changes

The Windows predictor limits neural IPC to the remaining per-cycle budget and validates each reply against the active request and input epoch. It can select a lower-cost mode for an ensemble-capable model or continue with current calibrated physics output. The public model supports one seed. Linux and native QNX retain their existing neural IPC paths. [Windows neural IPC](docs/NEREUS_RT_1.1.1_NEURAL_IPC.md)

The collision worker evaluates the usual risk and COLREG outputs before the ECO check. ECO can defer optional planner work while a verified no-action snapshot remains fresh and applicable. Required checks run under the selected search profile. Shared-memory ABI is 10 on Windows and 9 on Linux and QNX. [HELMFISH ECO](docs/HELMFISH_ECO.md)

## 5. Phase V audit candidate lifecycle and IPC

- The QNX diagnostic dispatcher uses a 50 ms receive timeout. Its thread frees the dispatch context on exit. The supervisor joins the thread, then detaches the registration and destroys the dispatch object. The timeout bounds the idle receive on the tested path. Handler execution and thread scheduling also contribute to shutdown time. [QNX dispatch timeout](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/d/dispatch_timeout.html), [QNX detach semantics](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/r/resmgr_detach.html)
- The diagnostic node follows `NEREUS_RT_NS`. Each read beginning at offset zero captures a bounded, coherent predictor status snapshot. Partial reads on the same open binding use that captured view. The service reports `unavailable` or `stale` when appropriate. The Phase V shared-memory ABI is version 7 and all cooperating binaries must be deployed together.
- A connected IPC client gives the request and reply transfer one wait budget. Linux uses nonblocking Unix-domain stream sockets. Windows uses overlapped named-pipe operations and drains completions after cancellation. Either host client closes the connection after a failed transaction so the caller can reconnect on a clean stream. A host server can retain an idle connection if its receive times out before any request-header bytes arrive. QNX applies one kernel timeout across the blocked send and reply phases of `MsgSendv`. Connection setup, QNX framing and CRC work, Windows cancellation cleanup, and scheduler resumption can add time to the caller's observed duration. [QNX timeout flags](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/t/timertimeout.html), [Windows cancellation semantics](https://learn.microsoft.com/en-us/windows/win32/FileIO/cancelioex-func)
- POSIX shared-memory names have one exclusive owner and the new object is created with mode `0600`. QNX disables and locks the physical-memory mapping ability for the process and descendants. Existing UID, required scheduling and public-channel abilities, and the rest of the system security policy define the remaining privilege boundary. [QNX ability configuration](https://www.qnx.com/developers/docs/8.0/com.qnx.doc.neutrino.lib_ref/topic/p/procmgr_ability.html)
- The collision worker polls for changed prediction publications with a 4 ms configured interval, alongside its configured pacing, freshness checks, and planner budgets. [Collision worker](src/services/nereus_collision_main.cpp)
