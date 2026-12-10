# NEREUS RT v1.0.0 — Release Notes (`GRIFFITH 1.0 + HELMFISH 1.0`)

## Hackathon publication candidate

Phase V is the conditionally qualified source candidate prepared for the repository. Phase IV remains deployed separately. The scientific figures link to the measured host improvement, native functional checks and remaining qualification limits. [Scientific figures](docs/media/research/README.md) · [Devpost](https://devpost.com/software/nereus-rt) · [Demonstration video](https://www.youtube.com/watch?v=P8Og0WxlcsQ)

> **Release & License:** Official **`v1.0.0`** public release licensed under **GNU Affero General Public License v3.0 (`AGPL-3.0`)**; see [LICENSE](LICENSE).  
> **Scope Notice:** **NEREUS RT** is distributed exclusively as a **simulation-only research prototype** containing original C++20/HTML/Python source code and independently trained synthetic open assets (`zero_proprietary_data: true`). Confidential thesis neural weights (`V4`/`E4`), `DaRUS-2905` logs/fitted coefficients, external proprietary simulator assets, proprietary QNX SDP runtime components/images, and QNX benchmark telemetry logs are omitted.

## Phase V independent audit candidate

Phase IV remains the preserved, conditionally qualified simulator candidate. Phase V verifies QNX service shutdown, diagnostic namespace and snapshot behavior, IPC transaction deadlines, and resource ownership in a separate build. It uses shared-memory ABI version 7 and keeps the original simulator authority boundaries and acceptance criteria. The model assets retain their existing hashes. See the candidate disposition and reproduction commands in the [qualification report](Validations.md) and [public evidence index](validation/PUBLIC_EVIDENCE.md).

---

## Historical v1.0.0 highlights

- **Six-Process QNX 8.0 Microkernel Isolation (`nereus_supervisor` + 5 Workers):**
  The QNX backend requests `SCHED_FIFO` priorities for the six processes and uses `MsgSendv`/`MsgReplyv` with `TimerTimeout`, CRC-32 framing, POSIX shared memory, `slog2f`, and a diagnostic resource manager. The collision service uses bounded publication polling. The runtime requests selected QNX abilities and runs within the deployment's security policy.
- **GRIFFITH `1.0` (`GRIFFITH_B3_Causal_C4_TCN`) Independently Trained Public Model:**
  - `161,452`-parameter pure-C++20 `NRTW0001` neural bundle ([models/nereus_griffith.nrtw](models/nereus_griffith.nrtw), `701,006` B) trained from scratch strictly on synthetic C++20 `SE(2)` + `DO-EKF` trajectories ([tools/training/n3_data_gen.cpp](tools/training/n3_data_gen.cpp); `1,804` episode-disjoint episodes / `30,668` windows; `zero_proprietary_data: true`).
  - Reduces held-out synthetic `test` (`3,740` windows) `120 s` causal ADE from `103.4 m` (`Public_T3_Causal`) to **`39.5 m`** (`25.2 m` operational `A5` vs `50.0 m` `T3_Operational`), with sub-2-millimeter PyTorch-vs-C++ `B3` trajectory parity (`0.00175 m` on Windows), conformal `HetCov` calibrated on `cal` (`89.93%` coverage on `test`), and calibrated `5-NN` OOD gating (`d0 = 3.01874`).
  - Preserves deterministic `Open_Baseline_PH_B3` ([models/nereus_open_baseline.nrtw](models/nereus_open_baseline.nrtw)) and immediate `TIER4 -> TIER3` passive `SE(2)` `IMEX` fallback + watchdog respawn on worker termination.
- **10,000-Vessel Risk-Adaptive Scaling & Offline Command UI:**
  - `0 / 120` prediction misses and `0 / 120` E2E misses per configuration across all `21` host benchmark matrices (`6..10,000` vessels, `0 / 2,520` total cycles per host OS; `0 / 5,040` across Windows 11 and Linux WSL2).
  - Embedded `100%` offline HTTP/SSE Maritime Command UI (`225.9–238.4 FPS` measured on host Chromium across `6..500` rendered targets).
- **Opt-In HELMFISH Strategic Planner & COLREG-1972 Engine:**
  - Deterministic Part B collision rules (`Rules 2, 5–10, 13–19`) plus persistent incumbent-challenger avoidance (`EXPERIMENTAL_AVOIDANCE`) with explicit unresolved-risk reporting on physical entrapments.
- **Native QNX Build/Codelab & Full Reproduction Guide:**
  - Updated [docs/QNX_CODELAB_TUTORIAL.md](docs/QNX_CODELAB_TUTORIAL.md) for hands-on microkernel/fault-injection labs and [tools/training/README.md](tools/training/README.md) for full end-to-end synthetic dataset generation and PyTorch training reproduction.

---

## Verification Summary (`v1.0.0`)

- **Regression status by candidate and platform** is recorded in [Validations.md](Validations.md) with the corresponding fixture and build provenance.
- **Endurance Harnesses Included:** Dedicated host ([tools/run_endurance_windows.ps1](tools/run_endurance_windows.ps1), [tools/run_endurance_linux.sh](tools/run_endurance_linux.sh)) and target ([tools/run_endurance_qnx.sh](tools/run_endurance_qnx.sh)) endurance runners are provided for local target testing (QNX benchmark metrics are withheld pending BlackBerry QNX Non-Commercial QDL Section 4.6(i) clarification).

---

## Important Limitations

NEREUS RT is a **simulation-only research prototype**, **not** certified maritime navigation hardware or software (`DISCLAIMER.md`, `KNOWN_LIMITATIONS.md`). GRIFFITH accuracy reflects synthetic simulations only and must not be interpreted as real-world sea-trial performance.
