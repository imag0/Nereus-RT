# Disclaimer & Non-Certification Notice

> **EXPERIMENTAL RESEARCH & SIMULATION SOFTWARE ONLY — NOT CERTIFIED FOR REAL-WORLD MARITIME NAVIGATION.**

1. **No Regulatory Certification:** NEREUS RT is an experimental real-time systems and maritime decision-support prototype. It is **not** certified, approved, or qualified as an Electronic Chart Display and Information System (ECDIS), Integrated Navigation System (INS), Radar Plotting Aid (ARPA), or autonomous COLREG compliance controller under **IMO MSC**, **COLREG 1972**, **IEC 61162**, **IEC 61508**, **IEC 62288**, **ISO 26262**, or any classification society standard.
2. **Human Watchkeeping Remains Mandatory:** Nothing produced by the DO-EKF, RACON radar associator, trajectory predictor, `ColregEngine`, or `StrategicNavigator` (**HELMFISH**) substitutes for qualified human bridge watchkeeping, proper visual/radar lookout (COLREG Rule 5), official Electronic Navigational Charts (ENCs), or certified shipboard equipment.
3. **Opt-In Experimental Avoidance (`EXPERIMENTAL_AVOIDANCE`):** NEREUS RT defaults to open-loop advisory `ROUTE_FOLLOWING`. The HELMFISH multi-encounter planner operates solely against synthetic world geometry and kinematic/hydrodynamic abstractions; under physically unsolvable multi-vessel entrapments, it reports `INFEASIBLE` / `UNRESOLVED_COLLISION_RISK`.
4. **No Warranty:** Provided "AS IS" without warranties of merchantability, fitness for a particular purpose, or operational safety.
