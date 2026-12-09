# NEREUS RT — Known Limitations & Scope Boundaries

This document explicitly distinguishes what is built and verified from current technical boundaries and public-repository exclusions.

1. **Excluded Thesis Assets & Synthetic-Only Training Scope for GRIFFITH:**
   - Proprietary thesis neural weights (`nereus_a5_v3.nrtw`), thesis reference distribution configs (`a5_v3_runtime_config.json`), empirical DaRUS-2905 replay logs/fitted coefficients, and confidential parity fixtures remain withheld from this public repository.
   - Out-of-the-box, this repository ships **GRIFFITH** (`models/nereus_griffith.nrtw`, `models/griffith_runtime_config.json`, `tests/parity/fixtures/griffith_vectors.json`), trained independently from scratch strictly on synthetic simulations from `tools/training/n3_data_gen.cpp` using public `VesselParams::default_open_patrol()` parameters, alongside the neutral **Open Synthetic Baseline** (`models/nereus_open_baseline.nrtw`, `models/open_baseline_manifest.json`). All **6** test suites (`unit_core_math`, `colreg_and_navigation`, `parity_open_baseline`, `parity_griffith`, `integration_multiprocess`, `fault_injection_recovery`) pass out-of-the-box.
   - **Synthetic vs. Real-World Accuracy:** GRIFFITH's held-out accuracy (`39.5 m` causal ADE / `25.2 m` operational ADE) and OOD behavior are measured strictly against synthetic simulated vessels and simplified aerodynamic/hydrodynamic disturbances. Synthetic benchmarks must **not** be treated as validated real-world accuracy against physical ships, live AIS/radar noise, or sea-trial data.

2. **Simulation-Only Target Execution Boundaries:**
   - **NEREUS RT** is strictly a **simulation-only research prototype**, never validated for physical marine SBC deployment or operational shipboard control.
   - Users building on externally supplied QNX Neutrino 8.0 (`x86_64`) targets using [deployment/qnx/nereus_rt.build](deployment/qnx/nereus_rt.build) should benchmark directly on their intended hardware (`QEMU`/SBC interrupt latency differs from bare-metal hardware; QNX benchmark measurements are omitted from this public repo pending QDL Section 4.6(i) clarification).

3. **Host OS Timing & Threading Differences:**
   - Windows Named Pipes / Win32 QPC / `CreateFileMapping` and Linux `AF_UNIX` `SOCK_SEQPACKET` validate IPC protocol parity and control-flow logic, but do **not** reproduce QNX microkernel priority inheritance across `MsgSendv`/`MsgReplyv` boundaries.
   - In HELMFISH multi-threaded candidate evaluation (`StrategicPlannerConfig::worker_threads`), ephemeral `std::thread` batch fork/join improves bare-metal workstation throughput, whereas `worker_threads = 1` reduces synchronization overhead under virtualized 4-vCPU QNX scheduling.

4. **Procedural Ocean, Radar Landmarks & COLREG Scope:**
   - `MaritimeScenarioGenerator` synthesizes continuous traffic (`6..10,000` vessels, up to `256` tracked IPC targets, `<= 96` HELMFISH threats, `512` background markers), irregular shipping lanes, non-circular hazard polygons, and RACON landmarks locally without external AIS receivers, NMEA-0183 serial buses, or S-57/S-101 ENCs.
   - COLREG logic covers deterministic kinematics for Part B Rules 2, 5–10, and 13–19; sound/light signals, day shapes, dynamic bathymetry, and human bridge watchkeeping are outside scope.

5. **HELMFISH Experimental Scope & Physical Entrapments:**
   - NEREUS RT defaults to **open-loop `ROUTE_FOLLOWING`**.
   - `EXPERIMENTAL_AVOIDANCE` (HELMFISH) is an opt-in research planner searching up to `600 s` across `<= 96` top prioritized threats and `<= 6` sequential legs; under physically inescapable entrapments, it reports `infeasible=1` (`UNRESOLVED_COLLISION_RISK` / `EMERGENCY_RISK_MINIMIZATION`) and executes least-risk separation maximization rather than claiming false safety.

6. **Endurance Testing Scope:**
   - Multi-hour (`8–12 h`) soak test runners ([tools/run_endurance_windows.ps1](tools/run_endurance_windows.ps1), [tools/run_endurance_linux.sh](tools/run_endurance_linux.sh), and [tools/run_endurance_qnx.sh](tools/run_endurance_qnx.sh)) are included in `tools/` for local verification on licensed user environments; public QNX endurance telemetry files are omitted pending vendor benchmark disclosure clarification.
