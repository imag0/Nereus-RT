# Security Policy & Threat Model

## Reporting Vulnerabilities

If you discover a security issue (memory safety bug, IPC parsing vulnerability, HTTP gateway flaw, or unintended path/data disclosure) in this repository, report it responsibly through **GitHub Private Vulnerability Reporting** at <https://github.com/imag0/Nereus-RT/security/advisories/new> rather than posting exploit payloads publicly.

---

## System Security & Safety Scope

NEREUS RT separates real-time estimation, neural inference, collision assessment, and browser visualization across process boundaries, and enforces explicit defensive bounds in research simulation:

1. **HTTP / SSE Gateway (`src/supervisor/http_gateway.cpp`):**
   - Intended **exclusively** for trusted local host loops or isolated lab networks (`127.0.0.1:8090` / private testbench VLAN).
   - Provides unauthenticated development endpoints (`/api/state`, `/api/stream`, `/api/world`, `/api/route`, `/api/fault`) for scenario reset, waypoint updates, and fault injection; **do not** expose port `8090` directly to the public internet without a reverse proxy, TLS, and authentication.
   - Serves static UI files strictly mapped from `--viz-dir` without arbitrary filesystem traversal.
2. **GNSS Spoofing & Fault Quarantine (`src/estimation/ekf_do.cpp`):**
   - Enforces monotonic sequence checks, measurement freshness TTL (`3.0 s`), velocity disagreement detection against gyrocompass + Doppler speed log, and $\chi^2$ Mahalanobis Normalized Innovation Squared (NIS) gating with delayed regime-shift recovery.
3. **Process & Privilege Isolation (`platform/qnx/`):**
   - On QNX 8.0, `nereus_neural` runs at strictly lower `SCHED_FIFO` priority (`16`) than estimation (`22`), collision (`21`), and prediction (`20`), with bounded synchronous `TimerTimeout` (`28 ms`) and dropped root/physical-memory privileges via `procmgr_ability()`.
4. **No Bundled Secrets or External Telemetry:**
   - Contains zero telemetry call-home hooks, API keys, SSH private keys, or external network dependencies.
