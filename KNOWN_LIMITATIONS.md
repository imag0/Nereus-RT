# NEREUS RT — Known Limitations & Scope Boundaries

This document explicitly distinguishes what is built and verified from current technical boundaries and public-repository exclusions.

1. **Excluded Thesis Assets & Synthetic-Only Training Scope for GRIFFITH:**
   - Proprietary thesis neural weights (`nereus_a5_v3.nrtw`), thesis reference distribution configs (`a5_v3_runtime_config.json`), empirical DaRUS-2905 replay logs/fitted coefficients, and confidential parity fixtures remain withheld from this public repository.
   - The public GRIFFITH model uses independently generated synthetic data from `tools/training/n3_data_gen.cpp` with `VesselParams::default_open_patrol()`. The repository also includes the neutral Open Synthetic Baseline. Candidate versions, navigation regressions, and current release gates are in the [validation report](Validations.md).
   - **Synthetic accuracy and calibration:** The C++ replay yielded 42.3 m in-domain and 84.5 m shifted causal ADE at 120 s. On the shifted set, 30 s coverage for the nominal 90% ellipse was 60.9%. Plan-conditioned training benchmarks use a separate prediction contract. Operational accuracy for physical ships remains unmeasured. [Synthetic evaluation](Validations.md#griffith-prediction-accuracy)

2. **Simulation-Only Target Execution Boundaries:**
   - **NEREUS RT** is strictly a **simulation-only research prototype**, never validated for physical marine SBC deployment or operational shipboard control.
   - Users building on externally supplied QNX Neutrino 8.0 (`x86_64`) targets using [deployment/qnx/nereus_rt.build](deployment/qnx/nereus_rt.build) should benchmark directly on their intended hardware (`QEMU`/SBC interrupt latency differs from bare-metal hardware; QNX benchmark measurements are omitted from this public repo pending QDL Section 4.6(i) clarification).

3. **Host OS Timing & Threading Differences:**
   - Windows named pipes and Linux `AF_UNIX` `SOCK_STREAM` exercise framing and control flow. QNX uses native kernel message passing and its own scheduling and priority-inheritance behavior. The VM timing captures describe their recorded workload and scheduler environment.
   - In HELMFISH multi-threaded candidate evaluation (`StrategicPlannerConfig::worker_threads`), ephemeral `std::thread` batch fork/join improves bare-metal workstation throughput, whereas `worker_threads = 1` reduces synchronization overhead under virtualized 4-vCPU QNX scheduling.

4. **Procedural Ocean, Radar Landmarks & COLREG Scope:**
   - `MaritimeScenarioGenerator` synthesizes continuous traffic (`6..10,000` vessels, up to `256` tracked IPC targets, `<= 96` HELMFISH threats, `512` background markers), irregular shipping lanes, non-circular hazard polygons, and RACON landmarks locally without external AIS receivers, NMEA-0183 serial buses, or S-57/S-101 ENCs.
   - COLREG logic covers deterministic kinematics for Part B Rules 2, 5–10, and 13–19; sound/light signals, day shapes, dynamic bathymetry, and human bridge watchkeeping are outside scope.

5. **HELMFISH Experimental Scope & Physical Entrapments:**
   - v1.1.1 starts in `EXPERIMENTAL_AVOIDANCE` with ECO enabled and search profile Auto. Open-loop `ROUTE_FOLLOWING` remains selectable. ECO lowers optional work only in scenes that satisfy its eligibility and plan validity checks. [HELMFISH ECO](docs/HELMFISH_ECO.md)
   - `EXPERIMENTAL_AVOIDANCE` (HELMFISH) is a simulator research planner searching up to `600 s` across `<= 96` top prioritized threats and `<= 6` sequential legs. Under physically inescapable entrapments, it reports `infeasible=1` (`UNRESOLVED_COLLISION_RISK` / `EMERGENCY_RISK_MINIMIZATION`) and executes least-risk separation maximization.
   - Some fixed-clock settings exhaust the search at different depths and still violate the port-approach replan and overtaking recovery assertions. The tested wall-clock regressions cover the named fixtures and profiles. [Phase V results](Validations.md#phase-v-independent-audit-corrections)

6. **Endurance Testing Scope:**
   - At the publication review, the original Phase I, III and IV endurance streams were still collecting observations. Qualification of Phase V covers the audited simulator profiles. Phase IV remains deployed separately.
   - Multi-hour (`8–12 h`) soak test runners ([tools/run_endurance_windows.ps1](tools/run_endurance_windows.ps1), [tools/run_endurance_linux.sh](tools/run_endurance_linux.sh), and [tools/run_endurance_qnx.sh](tools/run_endurance_qnx.sh)) are included in `tools/` for local verification on licensed user environments; public QNX endurance telemetry files are omitted pending vendor benchmark disclosure clarification.
   - Prior captures retain the runner versions and verdicts under which they started. Phase V distinguishes the runner's acceptance result from evidence completeness. Sampled QNX process data sizes can show growth over the capture and cannot by themselves establish leak freedom.

7. **Shared memory, scheduling, and privileges:**
   - The Phase V QNX diagnostic snapshot uses atomic words and checks for a complete generation. Wider data frames retain generation-checked copies and still lack a general cross-process concurrency proof. Collision consumes publications via bounded polling and has measured contention tails.
   - The explicit QNX physical-memory restriction is one part of process policy. The tested deployment retains other abilities and uses a common service identity. Its evidence establishes the specific restriction exercised in testing.
