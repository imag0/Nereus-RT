# NEREUS RT — Route-Based Navigation, Stability & COLREG 1972 Architecture

> **Non-Certified Advisory Research Prototype:** NEREUS RT is an experimental maritime research and decision-support platform. Deterministic COLREG evaluation and the optional simulation-only HELMFISH planner are **not** legally binding autonomous navigation determinations and are **not** certified under IMO COLREG, IEC 61162, IEC 61508, or ISO 26262. See [DISCLAIMER.md](DISCLAIMER.md).

---

## 1. Explicit Control vs Prediction Separation

Every control path in NEREUS RT preserves unidirectional separation between simulation truth and prediction/collision assessment:

```text
  [VoyagePlan / Waypoints] -> RoutePlanner (XTE, Wheel-Over, LOS)
                                    |
                                    v
  [NavOperatingMode] -----> SimulatedVesselController (inside nereus_telemetry)
  - ROUTE_FOLLOWING (DEFAULT, OPEN-LOOP w.r.t. prediction & collision)
  - SCRIPTED_ENCOUNTER (Deterministic naval trials)
  - EXPERIMENTAL_AVOIDANCE (Disabled by default, SIM-ONLY isolated plan)
                                    |
                                    v
                            SE(2) IMEX Truth -> Causal Sensors -> DO-EKF -> TrajectoryPredictor -> CollisionRiskEngine + ColregEngine
```

- **Open-Loop Guarantee (`ROUTE_FOLLOWING` & `SCRIPTED_ENCOUNTER`):** `nereus_predictor`, `nereus_neural`, and `nereus_collision` never read future avoidance intentions or inject rudder/RPS commands into `MaritimeScenarioGenerator`.
- **Route Planning (`src/navigation/route_planner.cpp`):** Supports up to `32` waypoints (`kMaxWaypoints`), course $\chi_k$, leg distance, signed cross-track error $e_{\text{xtd}}$, along-track distance $s$, wheel-over anticipation $d_{\text{wo}} = R_{\text{turn}} \tan(|\Delta\chi|/2)$, arrival radius transitions, ETA computation, live HTTP editing (`add_wp`, `move_wp`, `delete_wp`, `set_speed`, `reverse`, `reset`, `activate`), and drift compensation.

---

## 2. Multi-Target Prediction Stability Mechanisms

1. **10 Hz Anchored Causal History (`CausalHistoryRing::build_window`):** Anchors live `0.1 s` `x0`, `ctrl0`, and finite-difference velocities cleanly while maintaining multi-resolution historical windows.
2. **Rigid-Body DO-EKF Process Noise Tuning (`include/nereus_rt/estimation.hpp`):** Balances `q_velocity = {0.015, 0.008, 0.0015}` and `q_disturbance = {1.0e3, 1.0e3, 8.0e3}` to prevent high-frequency speed-log/gyro jitter from exciting spurious disturbance estimates.
3. **Target Cached Spline Advancement (`TrajectoryPredictor::advance_cached_prediction`):** Between low-frequency `RiskAdaptiveScheduler` recomputations, valid points shift forward in time and pin root index `0` to `TargetTrackFilter` estimates with explicit `freshness_age_s`, `prediction_seq`, and `eval_hz`.
4. **Hysteretic Tier, Risk & OOD Dwell:** Immediate escalation on rising threat; delayed demotion dwell (`15` cycles risk, `10` cycles model tier, `5` cycles OOD re-entry) plus `75 ms / 56 ms` shedding hysteresis and atomic `pred_seq` / `risk_seq` pairing.

---

## 3. Deterministic COLREG 1972 Engine (`src/colreg/colreg_engine.cpp`)

Evaluates **International Regulations for Preventing Collisions at Sea (COLREG 1972)** Part B — **Rules 2, 5–10, and 13–19** deterministically in C++20:

| Rule / Regime | Geometric & Kinematic Criteria | Obligation & Anti-Oscillation Behaviour |
|---|---|---|
| **Rule 13 (Overtaking)** | Target approaching `> 22.5 deg` abaft beam (`\|brg_rel\| >= 112.5 deg`, doubt zone `>= 107 deg`) with positive closing speed evaluated on **True Heading**. | Own overtaking -> `GIVE_WAY` (overrides Rule 18). Target overtaking -> `BEING_OVERTAKEN` (`STAND_ON`), latched until diverging past forward beam for `>= 12` cycles (`PAST_AND_CLEAR`). |
| **Rule 14 (Head-On)** | Reciprocal heading/COG difference (`>= 162 deg`) within bow corridor (`<= 12 deg`, doubt zone `18 deg`). | Mutual starboard alteration (`MUTUAL_STARBOARD`), penalizing port turns. |
| **Rules 15 & 16 (Crossing)** | Forward crossing sectors (`+/-12 deg .. +/-112.5 deg`) in sight between power-driven vessels. | Starboard target -> `GIVE_WAY` (keep clear, avoid crossing ahead); Port target -> `STAND_ON`, with `5`-cycle classification hysteresis. |
| **Rule 17 (Stand-On Escalation)** | `cpa_perm = 320 m`, `cpa_emerg = 185 m`. | **Stage 1:** `STAND_ON_MONITORING`. **Stage 2:** `STAND_ON_ACTION_PERMITTED` after `25` monitoring ticks (`2.5 s`) below `320 m` / `75 s`. **Stage 3:** `EMERGENCY_ACTION_REQUIRED` inside `185 m` / `38 s`. Enforces **Rule 17(c)** banning port turns against port-side targets. |
| **Rule 18 (Hierarchy & AIS Audit)** | Priority `NUC > RAM > CBD > FISHING > SAILING > POWER_DRIVEN` (overridden by Rule 13). | Audits kinematic contradictions (`AT_ANCHOR`/`MOORED`/`AGROUND` moving `> 1.5 m/s` or `NUC` `> 4.5 m/s`), flagging `ais_uncertain`. |
| **Rule 19 (Restricted Visibility)** | Active when `VisibilityRegime::RESTRICTED_VISIBILITY` is enabled. | Suppresses in-sight roles (`RESTRICTED_PRECAUTION`); applies Rule 19(d)(i)-(ii) turn constraints. |
| **Rules 9 & 10** | Context-aware rules for `narrow_channel` / `tss_corridor`. | Adjusts channel separation (`175 m`) and flags cross-lane crossings. |

---

## 4. HELMFISH Strategic Multi-Encounter Planner (`src/navigation/strategic_planner.cpp`)

When switched to `EXPERIMENTAL_AVOIDANCE` (`nav_mode = EXPERIMENTAL_AVOIDANCE`, disabled by default; see [helmfish.hpp](include/nereus_rt/helmfish.hpp) & [strategic_planner.hpp](include/nereus_rt/strategic_planner.hpp)):
- Maintains a persistent engagement state machine (`MONITOR -> PLAN -> COMMIT -> EXECUTE -> VERIFY -> RECOVER -> CLEAR`) with Earth-fixed leg locking, NO-ACTION baseline verification, and switching hysteresis.
- Screens up to **`96`** priority-ranked tracked threats and hazard polygons (`COAST_SHOAL`, `CHANNEL_BOUNDARY`) along a **`96`-interval** adaptive temporal grid out to **`600 s`** using swept-segment geometry checks and a 2nd-order yaw+lag+surge ownship surrogate.
- Discovers `36 x 4` polar space-time escape corridors, performs bounded depth-4 beam search with iterative deepening across course offsets, propulsion controls, and recovery legs (`AUTO`, `NORMAL`, `DEEP`, `EMERGENCY`, `SWARM_SURVIVAL`), and exposes a stateless counterfactual sequence evaluator (`evaluate_sequence` / `search_offline_reference`).
- Under unsolvable physical entrapments, explicitly sets `infeasible=1, manoeuvre_active=0, emergency_action_active=1` with `UNRESOLVED_COLLISION_RISK` / `EMERGENCY_RISK_MINIMIZATION` while preserving least-risk separation maximization.
