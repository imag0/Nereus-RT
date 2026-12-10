# QNX 8.0 Codelab: Fault-Tolerant, Risk-Adaptive Hybrid AI on QNX Neutrino RTOS 8.0

**Estimated Time:** 25–30 minutes  
**Target OS:** QNX Neutrino RTOS 8.0 (`x86_64`) — plus instant Linux POSIX / Windows parity builds  
**Prerequisites:**
- C++20 compiler (`g++` / MinGW) + CMake + Ninja to run host exercises immediately.
- Externally installed **BlackBerry QNX SDP 8.0** (`https://www.qnx.com/nc_qdl`) + **QEMU (`qemu-system-x86_64`)** or an `x86_64` QNX 8.0 target (virtual or physical hardware) to cross-compile and execute natively on QNX.

---

## What You Will Build and Observe

Deploying neural trajectory predictors inside safety-relevant maritime or robotic control loops exposes three classic real-time systems hazards:
1. **Heavy Runtimes Break Determinism:** Python / ONNX Runtime stacks introduce GC pauses, dynamic allocation jitter, and multi-hundred-megabyte memory footprints.
2. **Co-Location Blasts Critical Control:** Putting an experimental neural model in the same address space as state estimation or collision avoidance allows one inference stall or fault to blind safety logic.
3. **Uniform Compute Starves High-Risk Threats:** Evaluating every distant vessel at equal fidelity causes CPU starvation when vessel traffic scales to thousands of contacts.

In this codelab, you will walk through **NEREUS RT** and see how **QNX Neutrino RTOS 8.0** microkernel primitives solve all three simultaneously:
- **Zero-dependency pure-C++20 `.nrtw` inference (`GRIFFITH_1.0`)** isolated inside `nereus_neural` at `SCHED_FIFO` priority **16** — strictly lower than estimation (`22`), collision (`21`), and prediction (`20`), using preallocated inference buffers (`0` hot-path heap allocations).
- **Bounded `MsgSendv` with `TimerTimeout`** (`28 ms` cap), CRC-32 IEEE integrity checking, `_PULSE_CODE_DISCONNECT` kernel pulses, and automatic deterministic fallback from **TIER4 (`GRIFFITH_B3_Causal_C4_TCN`)** to **TIER3 passive `SE(2)` `IMEX` physics**.
- **Custom QNX Resource Manager (`/dev/nereus_rt`)** exposing live shared-memory safety state to standard POSIX commands (`cat /dev/nereus_rt`).
- **Risk-adaptive multi-fidelity scheduling** bounding prediction latency well inside the `100 ms` (`10 Hz`) cycle budget from `6` to `10,000` vessels.

---

## Architecture Overview

```text
             +-----------------------------------------------+
             |         nereus_supervisor (Prio 28)           |
             |  posix_spawn · waitpid · shm_open · Port 8090 |
             |  QNX Resource Manager (/dev/nereus_rt)        |
             +-----+---------+---------+----------+----------+
                   |         |         |          |
        50 Hz (P24)v         |         |          |
   +---------------+         |         |          |
   | nereus_       |         |         |          |
   | telemetry     |         |         |          |
   +-------+-------+         |         |          |
           | tele_svc        |         |          |
           v 50 Hz (P22)     |         |          |
   +---------------+         |         |          |
   | nereus_       |<--------+         |          |
   | estimator     |                   |          |
   | (9-D DO-EKF)  |                   |          |
   +-------+-------+                   |          |
           | est_svc                   |          |
           v 10 Hz (P20)               v (28 ms)  |
   +---------------+  MsgSendv   +-----+--------+ |
   | nereus_       |<===========>| nereus_neural| |
   | predictor     |  neural_svc | Prio 16      | |
   | TIER0..4 +MMG |  (Prio 16)  | Pure C++20   | |
   +-------+-------+             +--------------+ |
           | SHM v7 (PredictionBundle)            |
           v bounded polling (P21)                          |
   +---------------+                              |
   | nereus_       |<-----------------------------+
   | collision     |  (COLREG 1972 + HELMFISH)
   +---------------+
```

---

## Step 1 — Inspect QNX Process Isolation and Configured Abilities

Open [platform/qnx/qnx_clock_sched.cpp](../platform/qnx/qnx_clock_sched.cpp) and [platform/qnx/qnx_process_mgr.cpp](../platform/qnx/qnx_process_mgr.cpp):
1. Look at `set_realtime_priority(priority, fifo_policy)` using `pthread_setschedparam(..., SCHED_FIFO, ...)`. The supervisor ([src/services/nereus_supervisor_main.cpp](../src/services/nereus_supervisor_main.cpp)) launches each worker via `posix_spawn` and requests the following priorities:
   - `nereus_supervisor`: **28**
   - `nereus_telemetry`: **24** (`50 Hz`)
   - `nereus_estimator`: **22** (`50 Hz`)
   - `nereus_collision`: **21** (bounded publication polling)
   - `nereus_predictor`: **20** (`10 Hz`)
   - `nereus_neural`: **16** (request-driven)
2. Inspect `drop_excess_privileges()` calling QNX `procmgr_ability()`, requesting the needed priority and public-channel abilities while denying and locking physical-memory mapping in Phase V.
3. Inspect `monotonic_now_ns()` (`ClockTime(CLOCK_MONOTONIC, ...)`) and `sleep_until_ns()` (`clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)`), for absolute-time cycle pacing, plus `slog2f` structured logging.

---

## Step 2 — Bounded Synchronous `MsgSendv` IPC & Timeout Bounds

Open [platform/qnx/qnx_ipc.cpp](../platform/qnx/qnx_ipc.cpp):
1. Servers call `name_attach(nullptr, full_ep.c_str(), 0)` (isolated by optional `NEREUS_RT_NS` prefix) to register endpoints like `neural_svc`.
2. Every packet pairs a `WireHeader` (`magic = 0x4E525431`, sequence number, monotonic timestamp, `crc32_ieee`) with scatter-gather `iov_t` buffers (`SETIOV` + `MsgSendv` / `MsgReplyv`).
3. Before calling `MsgSendv(...)`, `IpcClient::send_receive(...)` arms a strict kernel deadline:
   ```cpp
   uint64_t t_ns = static_cast<uint64_t>(timeout_ms) * 1000000ULL;
   TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, nullptr, &t_ns, nullptr);
   long rc = MsgSendv(impl_->coid, siov, s_cnt, riov, r_cnt);
   ```
   Inside `nereus_predictor`, neural inference calls use a **`28 ms`** timeout inside the `100 ms` (`10 Hz`) cycle. If `nereus_neural` crashes or stalls, `_PULSE_CODE_DISCONNECT` or `ETIMEDOUT` fires immediately and `nereus_predictor` continues seamlessly with `TIER3` passive `SE(2)` `IMEX` physics.

---

## Step 3 — Expose Live Safety State at `/dev/nereus_rt`

Open [platform/qnx/qnx_resmgr.cpp](../platform/qnx/qnx_resmgr.cpp):
1. `start_qnx_resource_manager()` creates a QNX dispatch handle (`dispatch_create()`), initializes POSIX character device functions (`iofunc_func_init` + `iofunc_attr_init` with `S_IFCHR | 0444`), and attaches `/dev/nereus_rt` via `resmgr_attach(...)`.
2. Any POSIX tool or external QNX health monitor can inspect live state directly via VFS without touching internal IPC channels:
   ```sh
   cat /dev/nereus_rt
   # {"service":"nereus_rt","platform":"qnx_nto_8.0","tick_seq":1420,"sim_time_s":142.0,"target_count":24,"gnss_denied":0,"neural_fault":0,"cycle_p99_us":8920.5}
   ```

---

## Step 4 — Build & Boot Native QNX 8.0 (`x86_64`)

### Option A: Immediate Host Build on Linux / WSL2 (No QNX SDK Needed)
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

### Option B: Cross-Compile & Boot QNX 8.0 on QEMU or Target Hardware
Source your externally installed **QNX SDP 8.0** environment:
```sh
source ~/qnx800/qnxsdp-env.sh
cmake --preset qnx8-x86_64-release
cmake --build --preset qnx8-x86_64-release -j 8
```
To generate and boot a self-contained QEMU IFS image ([deployment/qnx/nereus_rt.build](../deployment/qnx/nereus_rt.build), bundling **GRIFFITH** + Open Synthetic Baseline under `/etc/nereus_rt/models/`):
```sh
sh tools/build_qnx.sh
qemu-system-x86_64 -m 1024 -smp 4 -nographic -serial mon:stdio \
  -kernel artifacts/nereus_rt_x86_64.ifs \
  -nic user,model=e1000,hostfwd=tcp::8090-:8090
```
Open `http://127.0.0.1:8090/` (or `http://<QNX_TARGET_IP>:8090/`) in any browser — the web HMI renders `100%` offline from embedded assets in `visualization/`.

---

## Step 5 — Hands-On Native QNX Experiments

On your running QNX 8.0 shell (or via SSH/QEMU console):

### Experiment 1: Run the Core Native Smoke Checks
```sh
./bin/nereus_rt_unit_tests
./bin/nereus_rt_colreg_tests
./bin/nereus_rt_parity_tests . --open
./bin/nereus_rt_parity_tests . --griffith
./bin/nereus_rt_integration_tests ./bin
./bin/nereus_rt_fault_tests ./bin
```
These standalone smoke commands cover the listed fixtures. The staged Phase V regression adds deterministic navigation, IPC, lifecycle, sensor and replay checks. [Native reproduction and results](../Validations.md#phase-v-independent-audit-corrections)

### Experiment 2: Kill `nereus_neural` Live (`TIER4 -> TIER3 -> TIER4`)
Start the 6-process supervisor (`--targets 24`) and inspect QNX priorities + live status:
```sh
pidin -F "%a %N %J %d" | grep nereus_
cat /dev/nereus_rt
slay -f nereus_neural
```
*Expected observation:*
- `nereus_predictor` immediately falls back to **TIER3 passive `SE(2)` `IMEX` physics** within the same `100 ms` cycle (`NEURAL_SERVICE_DOWN`), keeping collision risk continuous with zero dropped collision cycles.
- `nereus_supervisor` detects process exit in its `50 ms` `waitpid(..., WNOHANG)` poll, respawns `nereus_neural` via `posix_spawn` (`nereus_rt_fault_tests`), and restores `TIER4` `GRIFFITH` predictions cleanly.

### Experiment 3: GNSS Spoof / Blackout + Coastal RACON Radar Fusion
In the Maritime Command UI **Demonstration** tab (`Stages 7–8`) or **Fault & load injection** panel, toggle **GNSS blackout** or **GNSS spoof**:
- During GNSS blackout, DO-EKF smoothly bridges position with coastal RACON radar fixes (`RadarLandmarkAssociator`) + gyro/speed-log dead reckoning while `HetCov` uncertainty ellipses expand appropriately.
- During GNSS spoof, Mahalanobis $\chi^2_{0.999}$ NIS gating quarantines corrupted GNSS jumps before they poison trajectory predictions or trigger false HELMFISH avoidance turns.

### Experiment 4: Scale to 10,000 Vessels Under 100 ms Budget
Run the native scaling benchmark on QNX 8.0:
```sh
./bin/nereus_rt_bench --cycles 120 --out /tmp/results_qnx.json
```
*Expected observation:* Comparing `fixed_rate` vs `risk_adaptive` scheduling from `6` to `10,000` simulated vessels lets you evaluate latency/miss scaling and critical-threat trajectory agreement directly on your own licensed QNX 8.0 target.

---

## Codelab Completion Checklist

- [ ] Inspected QNX priority isolation (`28/24/22/21/20/16`) & `procmgr_ability()` confinement.
- [ ] Inspected bounded `MsgSendv` + `TimerTimeout` IPC and `/dev/nereus_rt` resource manager.
- [ ] Built and ran all 6 test suites natively (`unit`, `colreg`, `parity_open`, `parity_griffith`, `integration`, `fault`).
- [ ] Triggered live `nereus_neural` kill & verified `TIER3` seamless fallback + fast respawn.
- [ ] Measured `10,000`-vessel `risk_adaptive` scaling within the `100 ms` cycle budget.
