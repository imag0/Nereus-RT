# HELMFISH ECO engineering review

HELMFISH ECO is an opt-in scheduling mode for strategic planning in the NEREUS RT simulator. The development branch starts at review commit `cb332eb`. The original v1.1.1 review archive and evidence stay separate. ECO has no new weights or runtime assets.

## Runtime contract

The simulator starts in **Strategic avoidance** with search profile **Auto** and ECO off. The turning-circle trial starts in its dedicated scripted mode. Select **ECO** before selecting the search profile. ECO works with Auto, Normal, Deep, Emergency and Swarm survival. The gate runs first on each fresh collision evaluation. When full planning is due, HELMFISH uses the selected profile, with Auto resolving effort as usual. Choosing the Swarm survival search profile still permits safe ECO reuse. Activating the swarm simulation blocks reuse.

Use `POST /api/fault` with `{"action":"helmfish_eco","enabled":true}` to enable ECO and `{"action":"helmfish_profile","profile":"deep"}` to change the search profile independently. The older `"profile":"eco"` request enables ECO and retains the current search setting. The live API rejects unknown profile names and invalid ECO settings with HTTP 400. Scenario changes keep both settings. Reset All restores Auto and ECO off. Route following remains available through the Nav mode selector or `--nav-mode route` at startup. Engineering shows **DISABLED** while the strategic planner is switched off.

- The collision service still evaluates and publishes risk and COLREG for each fresh prediction according to its existing polling, spacing, and freshness rules. Only the asynchronous strategic job dispatch is eligible to bypass a launch.
- A full evaluation under the selected search profile must produce a valid, feasible **verified no-action** snapshot in MONITOR, with large CPA and hull-clearance margins. ECO reuses this snapshot and its original source timestamp. Active manoeuvres, incumbent verification, recovery, emergencies, compromised data, complex encounters, non-open-sea configurations, limited visibility, higher-density traffic, and restricted route geometry all require full work.
- The scheduler reevaluates eligibility on each fresh collision publication. The envelope checks low contact risk, distances, CPA, tracking freshness, target authority and manoeuvre observations. It compares current observations with the certificate's trajectory samples, motion and actuator state, wind/current, traffic and profile attributes, and route/control generations. Thresholds for ECO are conservative entry and reuse conditions. The underlying planner, CPA and COLREG thresholds retain their established values.
- Reuse requires one simulated second of stable eligible input. A certificate expires at **1.8 s** in either wall time or simulator time. Expiry or a relevant input change invalidates the certificate and schedules a full evaluation using the selected profile. After a relevant change, ECO waits for low-risk input to stabilize again. An in-progress result from a discarded generation cannot replace the current output.
- A cached no-action result grants no manoeuvre command. A change to the requested search profile alone allows an existing valid manoeuvre to keep its normal controller authority while its replacement is evaluated. Route, epoch or mode changes retract obsolete plans. The controller's existing age and validity gates remain in force.
- Windows GRIFFITH adaptation is independent. Tier 3 physics feeds the normal collision path during neural loss. A change in the ownship prediction tier invalidates an ECO certificate, and a stable eligible Tier 3 sequence can earn a new certificate.

Shared-memory ABI is 10 on Windows and 9 on Linux/QNX. Deploy the executables from the same build. Windows neural wire messages retain their v1.1.1 contract. ECO uses the existing planning mailbox on all three platforms.

## Source and observability

| Responsibility | Source |
| --- | --- |
| Profile, requested mode generation, payloads and shared diagnostic slot | `include/nereus_rt/types.hpp`, `include/nereus_rt/ipc.hpp` |
| Eligibility, input fingerprint, lease and hysteresis | `src/navigation/helmfish_eco.cpp` |
| Risk evaluation, dispatch, plan invalidation and generation checks | `src/services/nereus_collision_main.cpp` |
| Strict profile parsing and live status | `src/supervisor/http_gateway.cpp`, `POST /api/fault`, `GET /api/state` via `helmfish` |
| Engineering controls and readouts | `visualization/index.html`, `visualization/app.js` |

Engineering displays the requested search profile and the profile used for the last available evaluation, including during active ECO reuse. Its separate planner and ECO readouts show whether ECO is off, standing by, eligible or active. Executed searches count actual strategic evaluator calls while enabled, including no-action verification. Avoided searches count regular dispatch opportunities bypassed by a valid certificate. Forced refreshes can occur between regular dispatch opportunities, so the two counters do not reconstruct a baseline. Plan reuses count fresh collision publications carrying the certified result. Invalidation and safety override counts distinguish routine leases from safety-triggered returns. Execution latency measures wall time around the planner call. CPU time uses coordinator and candidate-thread CPU accounting, with the gate reported independently. The sampled CPU delta compares observed verified monitor calls and cached checks on the live instance. Process-wide savings require the separate paired benchmark. Short Windows CPU samples may fall below the OS accounting resolution.

## Reproduction

```powershell
cmake -S . -B build/win -G Ninja -DCMAKE_BUILD_TYPE=Release -DNEREUS_RT_BUILD_VALIDATION=ON
cmake --build build/win --parallel 8
ctest --test-dir build/win --output-on-failure
python validation/helmfish_eco_benchmark.py --build build/win --out build/eco-pairs
```

The Python runner starts fresh namespaces with matched seeds and conditions, reverses run order for the second repetition, and writes per-run distributions and raw timestamps. Its clear-water scene uses six controlled distant contacts in the validation build only. Production builds omit this fixture. Dense cases use the normal procedural world. The closed-loop C++ regression runs matching scenarios with ECO on and off for each of the five search settings. It checks exact command and state parity within each deterministic build and applies the same model and rule screen to both. For live profile coverage, start a dedicated validation supervisor with `NEREUS_RT_TEST_ECO_CLEAR_TRAFFIC=1` and run `python validation/helmfish_eco_benchmark.py --profiles-probe http://127.0.0.1:8090 --out build/eco-profiles.json`. The probe checks startup, ECO reuse in each profile, full effort in the selected profile after invalidation, and route-following deactivation. The fixtures exercise the application policy. Physical clearance and regulatory compliance require separate validation.

```powershell
.\deployment\host\build_windows_review.ps1 -OutputDirectory out/helmfish-eco-review
```

The existing native QNX regression runner includes the ECO fixture when staged alongside the standard test binaries. A 15-second open-water fixture focuses on eligibility and publication behavior. Dense and original startup encounters are deliberately expected to remain on normal planning. ECO remains opt-in pending independent contact, route and power/load campaigns. Real-world use and broad safety equivalence are outside this review.
