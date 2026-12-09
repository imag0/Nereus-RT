# NEREUS RT — QNX Neutrino RTOS 8.0 Integration Guide

## 1. Platform Backend Summary ([platform/qnx/](../platform/qnx/))

NEREUS RT isolates all QNX-specific system calls behind the cross-platform abstraction in [include/nereus_rt/platform.hpp](../include/nereus_rt/platform.hpp):

- **IPC ([platform/qnx/qnx_ipc.cpp](../platform/qnx/qnx_ipc.cpp)):**
  - `name_attach` / `name_open` scoped by optional `NEREUS_RT_NS` isolation namespace.
  - Zero-copy scatter-gather `MsgSendv` / `MsgReplyv` framed with `WireHeader` + `crc32_ieee` checksum (`CRC-32 IEEE`).
  - Bounded `TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, ...)` preventing priority inversion or neural deadlocks from stalling estimation or prediction.
  - Kernel `_PULSE_CODE_DISCONNECT` handling for immediate client cleanup on worker termination.
- **Scheduling, Timeouts, Logging & Privilege Drop ([platform/qnx/qnx_clock_sched.cpp](../platform/qnx/qnx_clock_sched.cpp)):**
  - `ClockTime(CLOCK_MONOTONIC, ...)` nanosecond monotonic timing + `clock_nanosleep` (`TIMER_ABSTIME`) cycle pacing.
  - `SCHED_FIFO` real-time priorities: Supervisor `28`, Telemetry `24`, Estimator `22`, Collision `21`, Predictor `20`, Neural `16`.
  - `procmgr_ability()` least-privilege confinement (`PROCMGR_AID_PRIORITY`, `PROCMGR_AID_PUBLIC_CHANNEL`, `PROCMGR_AID_MEM_PHYS`) and structured `slog2f` logging.
- **Process Supervision & Shared Memory ([platform/qnx/qnx_process_mgr.cpp](../platform/qnx/qnx_process_mgr.cpp)):**
  - `posix_spawn`, `kill(pid, SIGKILL)`, `waitpid(..., WNOHANG)`, and `shm_open` + `mmap` backing `SharedTelemetryState` (`version = 6` in [ipc.hpp](../include/nereus_rt/ipc.hpp)).
- **Custom QNX Resource Manager ([platform/qnx/qnx_resmgr.cpp](../platform/qnx/qnx_resmgr.cpp)):**
  - Attaches `/dev/nereus_rt` on a `dispatch_create()` loop (`resmgr_attach` + `iofunc_read_verify`) serving live JSON status snapshots directly to `cat /dev/nereus_rt`.

---

## 2. Cross-Compiling with QNX SDP 8.0

Ensure **QNX SDP 8.0** (`QNX_HOST`, `QNX_TARGET`) is installed externally and sourced (`qnxsdp-env.sh` on Linux/macOS/WSL2 or `qnxsdp-env.bat` on Windows):

```sh
source ~/qnx800/qnxsdp-env.sh
cmake --preset qnx8-x86_64-release
cmake --build --preset qnx8-x86_64-release -j 8
```

To build a bootable QEMU image (see [deployment/qnx/nereus_rt.build](../deployment/qnx/nereus_rt.build) — preconfigured with **GRIFFITH** + Open Synthetic Baseline under `/etc/nereus_rt/models/`; swap in custom `.nrtw` weights if desired):

```sh
sh tools/build_qnx.sh
```

---

## 3. Target Verification Commands (`<QNX_TARGET_IP>`)

On a live QNX Neutrino 8.0 target (`x86_64`, e.g. `/data/nereus_rt`):

```sh
# Inspect scheduled NEREUS worker priorities and memory
pidin -F "%a %N %J %d"

# Read live JSON runtime telemetry from custom QNX resource manager
cat /dev/nereus_rt

# Run all 6 standalone unit, COLREG, Open Baseline + GRIFFITH parity, 6-process integration, and fault-recovery suites
./bin/nereus_rt_unit_tests
./bin/nereus_rt_colreg_tests
./bin/nereus_rt_parity_tests . --open
./bin/nereus_rt_parity_tests . --griffith
./bin/nereus_rt_integration_tests ./bin
./bin/nereus_rt_fault_tests ./bin

# Start multi-process supervisor and web HMI on port 8090
./bin/nereus_supervisor --asset-root /data/nereus_rt --viz-dir /data/nereus_rt/visualization --scenario mixed_maritime --targets 24 --http-port 8090 --duration 0
```
