# NEREUS RT Benchmark Results

These are historical single-process host benchmarks, browser samples and original synthetic model evaluations. The matched Phase II WSL2 service timing used a separate six-process run. The C++ causal replay reports 42.3 m in-domain and 84.5 m shifted ADE at 120 s. The original training evaluation below reports 39.5 m and 84.1 m under its own evaluation procedure. The research figures use the C++ causal replay with the shipped assets. [Phase II service timing](Validations.md#phase-ii-release-hardening) · [Research figure methods](docs/media/research/README.md)

> **Simulation-Only Research Prototype:** **NEREUS RT** is a standalone, uncertified experimental maritime simulation and decision-support research prototype (**AGPL-3.0**). It is **not** intended or certified for operational shipboard navigation.
> **Synthetic-data scope:** Runtime benchmarks use public GRIFFITH where listed. Prediction comparisons also include named baselines, pilot checkpoints and plan-conditioned variants. The evaluation uses synthetic `n3_data_gen.cpp` episodes. Recorded accuracy applies to the corresponding synthetic evaluation conditions.
> **QNX Benchmark Disclosure Note:** While full QNX Neutrino RTOS 8.0 build recipes, source abstractions (`platform/qnx/`), and functional integration test suites are included, QNX performance/latency/endurance measurements are conservatively excluded from public repository artifacts and documentation pending formal vendor benchmark disclosure clarification (per BlackBerry QNX Non-Commercial QDL Section 4.6(i)). All QNX build and verification harnesses remain runnable locally by licensed QNX SDP 8.0 users.

---

## 1. Cross-Platform Host Scaling (`GRIFFITH_B3_Causal_C4_TCN`, 120 Cycles)

Sources: [benchmarks/results_windows.json](benchmarks/results_windows.json) and [benchmarks/results_linux.json](benchmarks/results_linux.json) (recorded via `nereus_rt_bench --cycles 120` with live 6-slot `GRIFFITH` `C4-TCN + A5 + B3 + HetCov + 5-NN OOD` inference):

| Fleet Size | Mode / Stress | Windows Mean / P99 (`pred miss / 120 cyc`, `RSS`) | Linux WSL2 Mean / P99 (`pred miss / 120 cyc`, `RSS`) | Active Scope (`Sim / Trk / MMG`) |
| :--- | :--- | :--- | :--- | :--- |
| **6** | `fixed_rate` | `4.00 / 4.95 ms` (`0 / 120`, `14.05 MB`) | `7.97 / 13.09 ms` (`0 / 120`, `12.39 MB`) | `6 / 6 / 6` |
| **48** | `risk_adaptive` | `4.86 / 7.44 ms` (`0 / 120`, `14.09 MB`) | `6.74 / 9.51 ms` (`0 / 120`, `12.69 MB`) | `48 / 48 / 48` |
| **128** | `fixed_rate` | `12.32 / 16.66 ms` (`0 / 120`, `14.14 MB`) | `15.94 / 20.30 ms` (`0 / 120`, `12.74 MB`) | `128 / 128 / 125` |
| **128** | `risk_adaptive` | `7.55 / 11.16 ms` (`0 / 120`, `14.14 MB`) | `9.01 / 11.53 ms` (`0 / 120`, `12.74 MB`) | `128 / 128 / 125` |
| **256** | `fixed_rate` | `21.20 / 28.39 ms` (`0 / 120`, `14.21 MB`) | `23.02 / 30.61 ms` (`0 / 120`, `12.82 MB`) | `256 / 256 / 64` |
| **256** | `risk_adaptive` | `13.40 / 22.38 ms` (`0 / 120`, `14.21 MB`) | `12.07 / 14.90 ms` (`0 / 120`, `12.82 MB`) | `256 / 256 / 64` |
| **1,024** | `risk_adaptive` | `12.53 / 19.31 ms` (`0 / 120`, `14.72 MB`) | `13.68 / 18.00 ms` (`0 / 120`, `13.28 MB`) | `1024 / 256 / 64` |
| **5,000** | `risk_adaptive` | `12.36 / 23.06 ms` (`0 / 120`, `17.33 MB`) | `15.89 / 24.45 ms` (`0 / 120`, `15.90 MB`) | `5000 / 256 / 64` |
| **10,000** | `risk_adaptive` | `12.83 / 20.46 ms` (`0 / 120`, `20.48 MB`) | `15.27 / 24.09 ms` (`0 / 120`, `18.88 MB`) | `10000 / 256 / 64` |
| **10,000** | `adaptive + CPU stress` | `23.35 / 34.27 ms` (`0 / 120`, `20.93 MB`) | `18.06 / 25.37 ms` (`0 / 120`, `19.14 MB`) | `10000 / 256 / 64` |

- Across **all 21** host benchmark configurations (`6` to `10,000` vessels, with and without 4-thread CPU contention), both host OS targets recorded **`0 / 120` prediction misses (`0 / 120` E2E misses)** per configuration (**`0 / 2,520`** total cycles per OS; **`0 / 5,040`** across Windows and Linux) against the `100 ms` (`10 Hz`) cycle deadline, with `crit_diff_120s_m = 0.992 m` at `10,000` vessels vs full-rate evaluation.

---

## 2. GRIFFITH Held-Out & OOD Trajectory Evaluation (Synthetic Benchmark)

Source: [benchmarks/griffith_eval_results.json](benchmarks/griffith_eval_results.json) (reproducible via [tools/training/README.md](tools/training/README.md)). Evaluated identically on **strictly episode-disjoint synthetic partitions (`1,804` episodes / `30,668` windows total)**: `test` (`220` episodes / `3,740` windows) and shifted `ood_test` (`132` episodes / `2,244` windows).

### 2A. Held-Out In-Domain Test (`3,740` Windows)

| Predictor (Contract) | ADE 120s | RMSE 120s | 15s FDE | 30s FDE | 60s FDE | 120s FDE | P95 FDE | P99 FDE | Hdg 120s | Disturbed SL XTE | Calm Nom XTE |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `CV` *(kinematic baseline)* | `78.2 m` | `155.2 m` | `5.1 m` | `18.8 m` | `65.8 m` | `204.7 m` | `715.5 m` | `984.5 m` | `31.44°` | `2.8 m` | `1.51 m` |
| `CTRV` *(kinematic baseline)* | `89.3 m` | `177.7 m` | `4.1 m` | `13.9 m` | `64.7 m` | `261.5 m` | `823.5 m` | `982.4 m` | `53.22°` | `35.8 m` | `7.51 m` |
| `Public_T3_Causal` *(physics)* | `103.4 m` | `189.7 m` | `5.1 m` | `17.8 m` | `77.5 m` | `294.6 m` | `867.3 m` | `1071.2 m` | `51.11°` | `107.6 m` | `13.00 m` |
| `Open_Baseline_PH_B3` *(neutral)* | `88.9 m` | `165.5 m` | `4.3 m` | `14.9 m` | `65.9 m` | `256.2 m` | `749.0 m` | `940.3 m` | `50.31°` | `80.8 m` | `10.90 m` |
| `GRIFFITH_Pilot_Causal_B3` *(pilot)* | `56.3 m` | `105.5 m` | `3.1 m` | `10.1 m` | `44.1 m` | `160.1 m` | `482.8 m` | `651.8 m` | `28.75°` | `22.2 m` | `3.97 m` |
| `GRIFFITH_Causal_A5_C4` | `45.4 m` | `85.3 m` | `4.0 m` | `10.4 m` | `35.0 m` | `126.6 m` | `403.8 m` | `606.8 m` | `20.80°` | `35.7 m` | `3.98 m` |
| **`GRIFFITH_Causal_B3` *(default)*** | **`39.5 m`** | **`83.4 m`** | **`2.3 m`** | **`7.2 m`** | **`29.1 m`** | **`115.3 m`** | **`406.0 m`** | **`596.2 m`** | **`19.89°`** | **`5.1 m`** | **`1.90 m`** |
| `Public_T3_Operational` *(planned)* | `50.0 m` | `85.2 m` | `5.4 m` | `14.0 m` | `41.8 m` | `129.4 m` | `347.7 m` | `541.3 m` | `21.19°` | `124.1 m` | `11.84 m` |
| `GRIFFITH_Pilot_Operational_A5` | `33.1 m` | `53.7 m` | `5.5 m` | `12.4 m` | `30.3 m` | `76.2 m` | `178.4 m` | `386.4 m` | `9.03°` | `43.5 m` | `2.55 m` |
| **`GRIFFITH_Operational_A5`** | **`25.2 m`** | **`42.0 m`** | **`3.8 m`** | **`8.5 m`** | **`22.3 m`** | **`60.5 m`** | **`168.8 m`** | **`262.7 m`** | **`7.90°`** | `37.9 m` | **`0.56 m`** |

- **Robustness & Safety Checks on `test`:**
  - **Cold-Start (`hist < 60 s`) ADE 120s:** `46.16 m` (`Public_T3_Causal` `92.87 m`, `-50.3%`)
  - **GNSS Outage ADE 120s:** `43.95 m` (`Public_T3_Causal` `124.33 m`, `-64.6%`)
  - **Conformal P3 (~90%) Coverage:** `89.93%` (`cal`: `90.00%` via `q_base_cal = 1.165655`)
  - **`wind_valid = 0` Environmental Mask Leakage:** `0.0 N` exact across all C++20 and PyTorch tests
  - **Calm Equilibrium:** physical displacement `0.00003 m`, `GRIFFITH_Causal_B3` eq drift `1.80 m`, `calm_nominal_ood_gate_min = 0.873` (`mean = 0.961`, `0%` false abstention)

### 2B. Out-of-Distribution Held-Out Test (`2,244` Windows, Unseen Vessel/Weather Shifts)

| Predictor | ADE 120s | 15s FDE | 30s FDE | 60s FDE | 120s FDE | P95 FDE | Hdg 120s | Notes |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |
| `CV` | `89.3 m` | `12.2 m` | `27.8 m` | `77.2 m` | `220.6 m` | `729.3 m` | `28.59°` | Zero-order kinematic ref |
| `CTRV` | `135.5 m` | `15.0 m` | `35.2 m` | `109.7 m` | `353.8 m` | `954.4 m` | `64.14°` | High turn overshoot |
| `Public_T3_Causal` | `171.7 m` | `17.4 m` | `45.0 m` | `141.5 m` | `443.6 m` | `1016.2 m` | `68.26°` | Unadapted OOD dynamics |
| `Open_Baseline_PH_B3` | `143.3 m` | `15.1 m` | `37.7 m` | `117.5 m` | `371.3 m` | `863.9 m` | `65.56°` | Neutral pass-through |
| `GRIFFITH_Pilot_Causal_B3` | `100.4 m` | `12.3 m` | `26.0 m` | `88.5 m` | `252.7 m` | `610.5 m` | `40.15°` | Pilot checkpoint |
| **`GRIFFITH_Causal_B3`** | **`84.1 m`** | **`11.2 m`** | **`26.3 m`** | **`71.7 m`** | **`212.9 m`** | **`589.2 m`** | **`31.12°`** | `ood_gate=0.816`, `abstain=2.36%` |
| `GRIFFITH_Operational_A5` | **`101.6 m`** | `17.5 m` | `37.6 m` | `91.2 m` | **`237.2 m`** | **`643.0 m`** | `34.31°` | vs T3 Op `135.1 m / 325.2 m` |

- On `ood_test`: Cold-start ADE `79.15 m` (T3 `150.26 m`), GNSS outage ADE `88.60 m` (T3 `184.75 m`).

---

## 3. PyTorch vs Pure-C++20 `.nrtw` Parity (`parity_griffith` & `parity_open_baseline`)

Verified via CTest across Windows 11 (`MinGW GCC`) and WSL2 Linux (`g++`) using [tests/parity/fixtures/griffith_vectors.json](tests/parity/fixtures/griffith_vectors.json) (`n = 8`) and [tests/parity/fixtures/open_baseline_vectors.json](tests/parity/fixtures/open_baseline_vectors.json) (`n = 6`):

- **`parity_griffith` (Windows / Linux CTest):** verifies sub-2-millimeter `b3_blend` 120s position parity against Python PyTorch reference vectors, plus `c4_fc4`, `a5_relax`, `a5_c4`, `e4_op_cond`, `het_cov`, and `ood_gate` numerical agreement (`0.00175 m` `b3_blend` position diff on Windows).
- **`parity_open_baseline` (Windows / Linux CTest):** verifies neutral pass-through `b3_open_blend` numerical parity across all 6 reference vectors.

---

## 4. HELMFISH Strategic Avoidance Suite & Live Frontend Rendering

- **HELMFISH 10-Scenario Benchmark (`nereus_rt_helmfish_bench`):** [helmfish_results_windows.json](benchmarks/helmfish_results_windows.json) and [helmfish_results_linux.json](benchmarks/helmfish_results_linux.json) — both host platforms pass `open_sea_clear_6v` (`345.9 m` min sep, `178.0 us` Windows / `233.8 us` Linux mean search), `port_approach_12v` (`224.1 m` min sep, `306.3 us` Windows / `412.6 us` Linux mean search, `THREAT_CLEAR_EARLY_RECOVER`), `synth_narrow_gap_10deg` (`139.1 m` sep, `THREAT_CLEAR_EARLY_RECOVER`), and report explicit `UNRESOLVED_COLLISION_RISK` / `EMERGENCY_RISK_MINIMIZATION` on physical entrapments (`swarm_50pct_64v`, `scaled_2048_mixed25`, `synth_true_physical_trap`).
- **Live Frontend Rendering (`tools/bench_frontend.py`, Chromium CDP `1600x960`):** Source [benchmarks/frontend_results.json](benchmarks/frontend_results.json) (running `GRIFFITH_B3_Causal_C4_TCN`, post-reset `ood_gate=0.976`, `cont_rmse=0.614 m`, `0` OOO packets):
  - `live_6`: **`238.4 FPS`**, P95/P99 `4.30 / 4.30 ms`, `7.56 MB` heap
  - `live_48`: **`232.0 FPS`**, P95/P99 `4.30 / 8.30 ms`, `2.28 MB` heap
  - `live_128`: **`230.8 FPS`**, P95/P99 `4.30 / 8.40 ms`, `4.04 MB` heap
  - `stress_250`: **`230.8 FPS`**, P95/P99 `4.40 / 8.40 ms`, `15.87 MB` heap
  - `stress_500`: **`225.9 FPS`**, P95/P99 `4.40 / 12.50 ms`, `22.08 MB` heap

---

## 5. Endurance & Long-Duration Stability Tooling

Endurance test harnesses are included for local execution on Windows ([tools/run_endurance_windows.ps1](tools/run_endurance_windows.ps1)), Linux ([tools/run_endurance_linux.sh](tools/run_endurance_linux.sh)), and independently licensed QNX 8.0 targets ([tools/run_endurance_qnx.sh](tools/run_endurance_qnx.sh)). Public QNX 8.0 endurance/performance telemetry logs are conservatively omitted pending formal BlackBerry QNX Non-Commercial QDL Section 4.6(i) clarification.

---

## 6. Reproducing Locally

```powershell
# Windows (runs full TIER4 GRIFFITH pipeline out-of-the-box)
.\build\windows-release\nereus_rt_bench.exe --cycles 120 --out benchmarks\results_local.json
.\build\windows-release\nereus_rt_helmfish_bench.exe --out benchmarks\helmfish_local.json
```

```sh
# Linux / WSL2
./build/linux-release/nereus_rt_bench --cycles 120 --out benchmarks/results_local.json
./build/linux-release/nereus_rt_helmfish_bench --out benchmarks/helmfish_local.json
```
