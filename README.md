# NEREUS RT — Fault-Tolerant Maritime Trajectory Prediction & Collision Avoidance (QNX 8.0 / POSIX / Windows)

> **License:** Licensed under the **GNU Affero General Public License v3.0 (`AGPL-3.0`)** — see [LICENSE](LICENSE).  
> **Simulation-Only Research Prototype:** **NEREUS RT** is an uncertified experimental simulation and real-time systems research prototype for maritime trajectory prediction and strategic encounter avoidance. It is **not** certified or intended for live shipboard navigation; see [DISCLAIMER.md](DISCLAIMER.md), [KNOWN_LIMITATIONS.md](KNOWN_LIMITATIONS.md), and [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).  
> **Independent Public Scope:** Confidential thesis neural weights (`V4`/`E4`), empirical `DaRUS-2905` logs/fitted coefficients, external proprietary simulator datasets, and proprietary QNX SDP runtime binaries/images (`.ifs`) are excluded. Out-of-the-box, **NEREUS RT** ships **GRIFFITH (`GRIFFITH_1.0`)**, trained exclusively from first-principles synthetic `SE(2)` + `DO-EKF` simulations via [tools/training/n3_data_gen.cpp](tools/training/n3_data_gen.cpp), alongside the neutral **Open Synthetic Baseline** (`models/nereus_open_baseline.nrtw`).

**NEREUS RT** is a standalone, zero-external-dependency **C++20 multi-process real-time maritime simulation and decision-support prototype** supporting **QNX Neutrino RTOS 8.0** (`x86_64`), **Linux POSIX**, and **Windows**, operating **100% offline** with zero external runtime libraries, Python dependencies, or browser CDNs.

---

## Key Capabilities

1. **Six-Process Microkernel Isolation (`nereus_supervisor` + 5 Workers):**
   Separates procedural traffic synthesis/sensor ingestion (`tele_svc`, P24, `50 Hz`), 9-state dimensionless DO-EKF estimation (`est_svc`, P22, `50 Hz`), pure-C++20 `.nrtw` inference (`neural_svc`, P16), risk-adaptive multi-fidelity prediction (`nereus_predictor`, P20, `10 Hz`), and COLREG/HELMFISH collision assessment (`nereus_collision`, P21, `10 Hz`) over bounded synchronous QNX IPC (`MsgSendv`/`MsgReplyv` + `TimerTimeout`, CRC-32 IEEE) and POSIX shared memory (`SharedTelemetryState`, `version = 6`), plus a custom QNX resource manager (`/dev/nereus_rt`).
2. **GRIFFITH (`GRIFFITH_1.0`) Hybrid Neural + Physics Prediction (`TIER0`–`TIER4`):**
   Executes the `161,452`-parameter `GRIFFITH_B3_Causal_C4_TCN` `NRTW0001` bundle purely in preallocated C++20 (`C4-TCN` dilated steering forecaster + `3`-seed Port-Hamiltonian `A5` residual encoder + `6`-slot horizon blender `B3` + operational `E4` branch + `cal`-conformalized `HetCov` + `5-NN` OOD gate), achieving sub-2-millimeter `120 s` PyTorch-vs-C++ parity and reducing held-out synthetic `120 s` causal ADE from `103.4 m` (`Public_T3_Causal`) to **`39.5 m`** (`25.2 m` operational `A5`).
3. **Instant Deterministic Physics Fallback & Fast Watchdog Respawn:**
   Hard termination or deadline stall (`> 28 ms` IPC cap) of `nereus_neural` triggers immediate predictor fallback to passive `TIER3_CALIBRATED_PHYSICS` (`SE(2)` Lie-group `IMEX`), preserves continuous collision risk evaluation with zero dropped cycles, and triggers automatic `posix_spawn` respawn.
4. **10,000-Vessel Multi-Fidelity Engine & Risk-Adaptive Scheduling:**
   Simulates up to **10,000** continuous vessels (`kMaxSimulatedVessels`) with **`256`** tracked IPC targets (`kMaxVessels`), capped `MMG RK4` hydrodynamic actors, **`512`** background radar markers, and risk-adaptive compute scheduling (`CRITICAL / HIGH / MODERATE / LOW` with hysteretic dwell), sustaining **`0 / 120` prediction misses** and **`0 / 120` E2E misses** across all `21` host configurations from `6` to `10,000` vessels (`0 / 2,520` total cycles per host OS; `0 / 5,040` across Windows and Linux).
5. **Deterministic COLREG 1972 & Opt-In HELMFISH Planner:**
   Evaluates COLREG Part B Rules 2, 5–10, and 13–19. Defaults to open-loop `ROUTE_FOLLOWING`. Switching to `EXPERIMENTAL_AVOIDANCE` engages **HELMFISH** (`MONITOR -> PLAN -> COMMIT -> EXECUTE -> VERIFY -> RECOVER -> CLEAR`), evaluating persistent incumbent-challenger avoidance trajectories out to `600 s` with explicit `UNRESOLVED_COLLISION_RISK` / `EMERGENCY_RISK_MINIMIZATION` reporting on physical entrapments.

---

## System Topology

```text
                  nereus_supervisor (SCHED_FIFO Prio 28)
       Watchdog · Respawn · SHM v6 Owner · /dev/nereus_rt · HTTP :8090
         |              |             |             |             |
         v              v             v             v             v
  nereus_telemetry -> nereus_estimator -> nereus_predictor <-> nereus_neural
    (50 Hz, P24)       (50 Hz, P22)        (10 Hz, P20)     (P16, 28ms timeout)
                                                |
                                                v  (SHM v6 PredictionBundle)
                                         nereus_collision (10 Hz, P21)
                                   HELMFISH Strategic Planner (~2 Hz)
```

---

## Maritime Command UI Screenshots (`100%` Offline Web HMI)

| Tactical Mode (`port_approach`, 24 vessels) | Engineering Mode (IPC + Layer Stack + DO-EKF) |
| :---: | :---: |
| ![Tactical Mode](docs/images/ui_tactical.png) | ![Engineering Mode](docs/images/ui_engineering.png) |

| Night Radar + HELMFISH Avoid (`crossing_lanes`) | Demonstration Stage 3/12 (Live Anytime Walkthrough) |
| :---: | :---: |
| ![Night Experimental Mode](docs/images/ui_night_experimental.png) | ![Demonstration Mode](docs/images/ui_demonstration.png) |

---

## Published Benchmark & Synthetic Accuracy Summary

> Full host tables and held-out synthetic `test` (`3,740` windows) & `ood_test` (`2,244` windows) comparisons are documented in [BENCHMARK_RESULTS.md](BENCHMARK_RESULTS.md). Native QNX 8.0 performance measurements are conservatively omitted from public artifacts pending BlackBerry QNX Non-Commercial QDL Section 4.6(i) disclosure clarification; users with a licensed QNX SDP 8.0 installation can build and benchmark directly using `cmake --preset qnx8-x86_64-release` and `tools/`.

- **Cross-Platform Host Scaling (`nereus_rt_bench --cycles 120`, `mixed_maritime`, `GRIFFITH_B3_Causal_C4_TCN`):**
  - **6 vessels (`fixed_rate`):** Windows `4.00 ms` mean (`4.95 ms` P99, `14.05 MB` RSS), Linux `7.97 ms` (`13.09 ms`, `12.39 MB` RSS) — `0 / 120` misses.
  - **256 vessels (`risk_adaptive`):** Windows `13.40 ms` (`22.38 ms`, `14.21 MB` RSS), Linux `12.07 ms` (`14.90 ms`, `12.82 MB` RSS) — `0 / 120` misses.
  - **10,000 vessels (`risk_adaptive`):** Windows `12.83 ms` (`20.46 ms`, `20.48 MB` RSS), Linux `15.27 ms` (`24.09 ms`, `18.88 MB` RSS) — `0 / 120` misses (`23.35 ms` / `34.27 ms` P99 on Windows and `18.06 ms` / `25.37 ms` P99 on Linux under 4-thread CPU stress; `0 / 120` misses).
- **Synthetic Prediction Accuracy (`GRIFFITH_B3_Causal_C4_TCN` on `test`, `3,740` windows):** `120 s` causal ADE `39.5 m` (`Public_T3_Causal` `103.4 m`), operational `A5` ADE `25.2 m` (`Public_T3_Operational` `50.0 m`), conformal P3 coverage `89.93%`.
- **Live Chrome Frontend Benchmark (`tools/bench_frontend.py`, `1600x960`):** `225.9–238.4 FPS` (`4.30–12.50 ms` P99, `0` out-of-order SSE packets across `6..500` targets).
- **Test Suites (`6 / 6` passing across Windows 11 and WSL2 Linux):** `unit_core_math`, `colreg_and_navigation`, `parity_open_baseline`, `parity_griffith` (`0.00175 m` `b3_blend` parity on Windows), `integration_multiprocess`, and `fault_injection_recovery`.

---

## Model Assets & Standalone Training Reproduction

This repository ships two zero-proprietary `.nrtw` bundles (`zero_proprietary_data: true`):
- [models/nereus_griffith.nrtw](models/nereus_griffith.nrtw) (`701,006` B) & [models/griffith_runtime_config.json](models/griffith_runtime_config.json) — Default trained `GRIFFITH_B3_Causal_C4_TCN` bundle trained from scratch across **`1,804` episode-disjoint synthetic episodes (`30,668` windows)** via [tools/training/](tools/training/README.md).
- [models/nereus_open_baseline.nrtw](models/nereus_open_baseline.nrtw) & [models/open_runtime_config.json](models/open_runtime_config.json) — Deterministic neutral synthetic baseline generated by [tools/generate_open_assets.py](tools/generate_open_assets.py).

---

## Quick Start & Build Instructions

### Windows (MinGW-W64 GCC + Ninja)
```powershell
cmake --preset windows-mingw-release
cmake --build --preset windows-mingw-release -j 8
ctest --preset windows-mingw-release --output-on-failure

# Launch 6-process offline UI at http://127.0.0.1:8090/:
powershell -ExecutionPolicy Bypass -File tools\launch_demo.ps1
```

### Linux / WSL2 (Native POSIX Backend)
```sh
sh tools/build_linux.sh
./build/linux-release/nereus_rt_unit_tests
./build/linux-release/nereus_rt_colreg_tests
./build/linux-release/nereus_rt_parity_tests . --open
./build/linux-release/nereus_rt_parity_tests . --griffith
./build/linux-release/nereus_rt_integration_tests ./build/linux-release
./build/linux-release/nereus_rt_fault_tests ./build/linux-release

sh tools/launch_demo.sh
```

### QNX SDP 8.0 Cross-Compilation & Target Execution
Obtain **QNX SDP 8.0** externally via BlackBerry QNX (`https://www.qnx.com/nc_qdl`). Zero QNX proprietary runtime binaries are distributed in this repository.

```sh
source ~/qnx800/qnxsdp-env.sh
cmake --preset qnx8-x86_64-release
cmake --build --preset qnx8-x86_64-release -j 8

# Optional QEMU IFS bootable image:
sh tools/build_qnx.sh

# On QNX 8.0 target:
./bin/nereus_supervisor --asset-root . --viz-dir ./visualization --scenario mixed_maritime --targets 24 --http-port 8090 --duration 0
```
Open `http://<QNX_TARGET_IP>:8090/` in a browser, inspect `cat /dev/nereus_rt`, or monitor processes with `pidin`.

---

## Key Limitations & Safety Disclaimer

NEREUS RT is a **simulation-only research prototype** — **not** certified under IMO COLREG, IEC 61162, IEC 61508, or ISO 26262. All accuracy numbers for **GRIFFITH** reflect strictly synthetic simulated vessels and must **not** be treated as real-world sea-trial validation. See [KNOWN_LIMITATIONS.md](KNOWN_LIMITATIONS.md) and [DISCLAIMER.md](DISCLAIMER.md).

---

## Documentation Index

- [ARCHITECTURE.md](ARCHITECTURE.md) — 6-process isolation, DO-EKF equations, multi-tier prediction, scheduler policy
- [COLREG_AND_NAVIGATION.md](COLREG_AND_NAVIGATION.md) — Route guidance, HELMFISH avoidance, and COLREG 1972 engine
- [BENCHMARK_RESULTS.md](BENCHMARK_RESULTS.md) — GRIFFITH synthetic accuracy, PyTorch/C++ parity & host scaling benchmarks
- [tools/training/README.md](tools/training/README.md) — Standalone GRIFFITH synthetic dataset & training reproduction guide
- [docs/QNX_INTEGRATION.md](docs/QNX_INTEGRATION.md) — QNX 8.0 IPC, shared memory, `/dev/nereus_rt`, and IFS build notes
- [docs/QNX_CODELAB_TUTORIAL.md](docs/QNX_CODELAB_TUTORIAL.md) — Hands-on QNX 8.0 codelab walkthrough
- [RELEASE_NOTES.md](RELEASE_NOTES.md) — `v1.0.0` release notes
- [KNOWN_LIMITATIONS.md](KNOWN_LIMITATIONS.md) — Scope boundaries and non-certification caveats
- [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) — Third-party schemas, datasets, and platform license notices
- [SECURITY.md](SECURITY.md) — Security scope and vulnerability reporting guidance
- [DISCLAIMER.md](DISCLAIMER.md) — Maritime safety and non-certification notice
