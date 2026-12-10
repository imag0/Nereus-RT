# NEREUS RT — QNX Neutrino RTOS 8.0 Integration Guide

## 1. Platform Backend Summary ([platform/qnx/](../platform/qnx/))

NEREUS RT isolates all QNX-specific system calls behind the cross-platform abstraction in [include/nereus_rt/platform.hpp](../include/nereus_rt/platform.hpp):

- **IPC ([platform/qnx/qnx_ipc.cpp](../platform/qnx/qnx_ipc.cpp)):**
  - `name_attach` / `name_open` scoped by optional `NEREUS_RT_NS` isolation namespace.
  - Zero-copy scatter-gather `MsgSendv` / `MsgReplyv` framed with `WireHeader` + `crc32_ieee` checksum (`CRC-32 IEEE`).
  - `TimerTimeout(CLOCK_MONOTONIC, _NTO_TIMEOUT_SEND | _NTO_TIMEOUT_REPLY, ...)` covers the kernel-blocked request and reply phases. The predictor checks the response and can use physics after an inference timeout.
  - Kernel `_PULSE_CODE_DISCONNECT` handling for immediate client cleanup on worker termination.
- **Scheduling, Timeouts, Logging & Privilege Drop ([platform/qnx/qnx_clock_sched.cpp](../platform/qnx/qnx_clock_sched.cpp)):**
  - `ClockTime(CLOCK_MONOTONIC, ...)` nanosecond monotonic timing + `clock_nanosleep` (`TIMER_ABSTIME`) cycle pacing.
  - `SCHED_FIFO` real-time priorities: Supervisor `28`, Telemetry `24`, Estimator `22`, Collision `21`, Predictor `20`, Neural `16`.
  - `procmgr_ability()` requests the needed scheduling and channel abilities. Phase V denies and locks physical-memory mapping for the service family. The deployment's identity and security policy govern remaining abilities.
- **Process Supervision & Shared Memory ([platform/qnx/qnx_process_mgr.cpp](../platform/qnx/qnx_process_mgr.cpp)):**
  - `posix_spawn`, checked child ownership with `waitpid`, graceful shutdown with bounded escalation, and an exclusive `shm_open` + `mmap` owner. Phase V uses shared-memory ABI version 7. [Shared-memory definition](../include/nereus_rt/ipc.hpp)
- **Custom QNX Resource Manager ([platform/qnx/qnx_resmgr.cpp](../platform/qnx/qnx_resmgr.cpp)):**
  - Serves coherent JSON status through `/dev/nereus_rt` or `/dev/nereus_rt_<namespace>`. The Phase V dispatcher has a receive timeout and releases its context before detach.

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

# Run validation-enabled Release binaries from a separately staged candidate
sh validation/qnx_target.sh regression evidence/regression

# Start multi-process supervisor and web HMI on port 8090
./bin/nereus_supervisor --asset-root /data/nereus_rt --viz-dir /data/nereus_rt/visualization --scenario mixed_maritime --targets 24 --http-port 8090 --duration 0
```
