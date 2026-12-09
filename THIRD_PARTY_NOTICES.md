# Third-Party Notices & Attributions

> **License Notice:** **NEREUS RT** original source code and approved open model assets (`GRIFFITH` and `Open Synthetic Baseline`) are licensed under the **GNU Affero General Public License v3.0 (`AGPL-3.0`)**; see [LICENSE](LICENSE). The notices below document external datasets, conceptual references, and target OS agreements relevant to building or extending **NEREUS RT**.

---

## 1. University of Stuttgart DaRUS-2905 Dataset (`CC BY 4.0`, Optional External Input)

- **Source:** Maritime vessel dynamics & maneuvering reference dataset **DaRUS-2905**, University of Stuttgart Data Repository (`https://darus.uni-stuttgart.de/`).
- **Upstream License:** Creative Commons Attribution 4.0 International (**CC BY 4.0**).
- **Usage Scope:** This public repository uses **first-principles synthetic 52 m twin-azimuth patrol-vessel parameters** (`VesselParams::default_open_patrol()`, with `default_darus_patrol()` retained solely as an alias to `default_open_patrol()`) and bundles **zero** fitted DaRUS hydrodynamic coefficients, raw DaRUS telemetry files, or trained thesis weights. Only the optional CLI hook `load_darus_replay()` (`--replay <json>`) remains available if an operator externally supplies CC BY 4.0 replay data.

## 2. `deepsysid` (`MIT License`)

- **Upstream License:** **MIT License**.
- **Usage Scope:** Conceptual parameter structure and state/control naming conventions for maritime vessel identification (`VesselParams` field organization), without bundling `deepsysid` Python source files.

## 3. NTNU `colav-simulator` Conceptual Framing (`MIT License`)

- **Upstream License:** **MIT License**.
- **Usage Scope:** Scenario framing for COLREGs multi-vessel encounter testing (`COLREG 1972` crossing/head-on/overtaking benchmarks and encounter metrics). All C++20 simulation and HELMFISH code is independently implemented with zero copied `colav-simulator` source code.

## 4. BlackBerry QNX Software Development Platform 8.0 (`QNX Non-Commercial QDL`)

- **Agreement:** QNX Software Development Platform 8.0 (*QNX Everywhere* / Non-Commercial QNX Development License, `https://www.qnx.com/nc_qdl`).
- **Redistribution Notice:** **Zero** BlackBerry QNX proprietary runtime binaries, shared objects (`libc.so`, `procnto*`, `libslog2.so`, `libsocket.so`), headers, or bootable `.ifs` images are included in this repository. Users targeting QNX Neutrino RTOS 8.0 must install QNX SDP 8.0 independently under their own applicable BlackBerry QNX license (and obtain commercial runtime licensing before distributing compiled QNX OS images or products).

## 5. Runtime Dependencies

- **C++20 Core & Services:** Built solely against standard C++20 STL plus OS-native SDK APIs (Win32 on Windows, POSIX/glibc on Linux, QNX Neutrino SDK on QNX). Zero external C++ third-party libraries.
- **Maritime Command UI (`visualization/`):** Self-contained vanilla HTML/CSS/JS using local system fonts; zero external CDNs or npm packages.
- **Python Utilities & Offline Training (`tools/`):** Runtime asset utilities (`generate_open_assets.py`, `bench_frontend.py`, `endurance_runner.py`) use pure Python standard library (`audit_dataset.py`, `n3_models.py`, and `train_n3_open.py` in `tools/training/` optionally use **PyTorch** [BSD-3-Clause] and **NumPy** [BSD-3-Clause] when reproducing GRIFFITH training locally; C++20 inference remains zero-dependency).
