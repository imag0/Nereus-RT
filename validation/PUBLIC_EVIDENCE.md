# NEREUS RT qualification evidence

## Publication evidence

Phase V is the source candidate prepared for publication. Phase IV remains the separately deployed candidate. The original Phase I, III and IV endurance streams were still collecting observations at the publication review and had no closing verdict.

[Scientific figures and receipts](../docs/media/research/README.md) · [Phase V source and asset verification](evidence/phase5/qualification-provenance.json)

## Phase V independent audit corrections

**Phase V is CONDITIONALLY QUALIFIED for the audited simulator profiles.** The Phase IV runtime, evidence and endurance deployment retain their original provenance and conditional simulator qualification. Phase V uses the same model assets and original navigation and authority checks. [Candidate gate table](../Validations.md#phase-v-independent-audit-corrections)

- The native resource-manager harness passed 100 cycles, including 50 with an independent reader connected during shutdown. The supervisor passed another 100 cycles, each with five observed workers reaped. These runs verified cleanup of the tested namespaced resources during normal shutdown. [Component fixture](qnx_lifecycle.cpp), [supervisor fixture](phase5_lifecycle.sh)
- The standard release regression passed 11 checks each on Windows, WSL and native QNX. The native integrated fault campaign passed all 13 scenarios. A local split-reply fixture checked a single request/reply budget on both host platforms. [Native regression runner](qnx_target.sh), [IPC fixture](ipc_probe.cpp)
- The native two-instance check verified namespace isolation and continued updates after one instance stopped. The same check confirmed that QNX denied physical-memory mapping for the inspected supervisor and its five workers. [Namespace fixture](phase5_namespace.sh)
- All 20 targeted native resets passed under the original threshold. Windows, WSL and QNX matched the portable numerical cases and 2-million-tick replay digest. [Portable comparison](evidence/phase5/portable-parity.json)
- The collision worker uses bounded polling for prediction publications. The nominal comparison and two external-load repetitions met the publication arm's existing timing reference. The external-load tail remained elevated before prediction publication. Constrained-search planner failures remain under the original port-approach replan and overtaking recovery assertions. The diagnostic slot has its own concurrency test. Wider data frames still lack general concurrency verification. [Known limitations](../KNOWN_LIMITATIONS.md), [native reproduction](../Validations.md#native-reproduction)

Raw QNX traces, measured timing, native staged binary hashes and deployment inventory stay in the local development evidence store under the repository disclosure policy.

## Phase IV release blocker resolution

**CONDITIONALLY QUALIFIED for the tested simulator demonstration profiles.** Phase IV closes the reproduced Phase III regressions with the original acceptance criteria. Additional constrained-search fixtures still fail, and the Phase IV QNX supervisor requires explicit cleanup. The earlier endurance campaigns retain their original binaries and provenance. [Phase IV gate table and qualification limits](../Validations.md#phase-iv-release-blocker-resolution)

Windows and WSL build manifests record identical runtime, model and validation-source fingerprints. Both hosts passed the full regression suite. The Windows navigation receipt includes the additional fixed-clock failures. [Windows build](evidence/phase4/windows-provenance.json), [WSL build](evidence/phase4/wsl-provenance.json), [navigation results](evidence/phase4/host-navigation.json)

The separate QNX 8.0 x86-64 candidate passed 100 nominal and 100 controlled-stress resets under the original 10 m criterion. The archived Phase III result remains 96 passes in 100 trials. The Phase IV native regression passed all 10 checks. The port-approach and overtaking wall-clock fixtures each passed all eight native repeats. Windows, WSL and QNX agreed on the numerical vectors and the 2-million-tick replay digest. [Portable comparison](evidence/phase4/portable-parity.json)

All 13 native fault scenarios passed on the Phase IV build. Publication polling retained its paired timing improvement and met the end-to-end reference in nominal, in-app stress and full-ensemble contention runs, with zero recorded worker duration misses. The full-ensemble contention tail was higher than in Phase III, with most of the added latency occurring before prediction publication. A separate Phase IV endurance capture has started. [Phase IV gate table](../Validations.md#phase-iv-release-blocker-resolution)

Use the Release build on each host. The budget argument is the elapsed time reported per call to the injected clock. It controls search completion reproducibly and does not model a measured CPU slowdown.

```text
nereus_rt_colreg_tests --port-approach 1900
nereus_rt_colreg_tests --port-approach 2600
nereus_rt_colreg_tests --overtaking 800
nereus_rt_colreg_tests --overtaking 1200
```

Use the same fixtures with a licensed isolated QNX guest and the hash-verified Phase IV build. The standard native reset campaign uses the original experimental-navigation workload. The runner retains raw native observations in Git-ignored storage.

```text
python validation/phase3_qnx.py reset --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase4_candidate --out artifacts/scratch/phase4/reset-run --targets 6 --resets 200 --nominal 100 --window 5
```

Run the staged regression and the portable parity workloads from their respective Release builds.

```text
cd /data/nereus_phase4_candidate
sh validation/qnx_target.sh regression evidence/phase4-regression
bin/nereus_validation_numerical 20261210 1024 0 vectors
bin/nereus_validation_replay 20261211 20000 3 100
```

For native fault and timing checks, reuse the SSH and stage options from the reset command. Run the `fault` profile with `--targets 48`. Run the paired `timing` profile with `--targets 48 --seconds 90`, then with `--targets 48 --seconds 45 --stress --stages`. Run the full-ensemble contention arm with `--targets 48 --seconds 45 --external-load --stages` and stage the QNX build of `validation/cpu_load.cpp` as `validation-tools/cpu_load`. The separate candidate soak uses the `endurance` profile with `--targets 48 --seconds 86400`. Use a fresh `--out` directory for each run.

## Phase III final qualification

**NOT QUALIFIED.** The frozen Phase II runtime passed portable parity and demonstrated the publication-triggered collision latency improvement on QNX. The native reset and navigation regressions and the Windows overtaking failure keep release qualification open. The dedicated VMware guest runs native QNX binaries and services. The existing Phase I endurance deployment remains separate. [Full gate table and evidence](../Validations.md#phase-iii-final-qualification)

| Verified item | Result |
|---|---|
| Host regression | 10 of 10 on Windows and WSL. An additional Windows wall-clock repeat reproduced the overtaking lifecycle failure. |
| Native functional regression | 9 of 10 on a dedicated QNX 8.0 x86-64 VMware guest. Port-approach plan switching exceeded the original limit. |
| Native reset continuity | 96 of 100 simulator resets met the original 10 m limit. The reset qualification failed. |
| Portable parity and replay | Windows, WSL and QNX agreed on 3,328 numerical fields within the existing tolerance. All three builds matched the replay digest for 20,000 encounters and 2 million simulated ticks. [Comparison](evidence/phase3/portable-parity.json) |
| Native nominal timing | A sequential paired comparison established that the production publication-triggered path met the end-to-end latency reference with zero recorded worker duration misses. Quantitative native timing remains in the local development evidence. |
| Native controlled timing | Publication timing met the reference in both the in-app stress mode and an independent bounded CPU-load run using full-ensemble inference. These are sample-based measurements inside the dedicated guest. |
| Native fault behavior | All 13 scenarios passed. During neural suspension, live physics predictions and collision assessment continued, with hybrid output restored after resume. Freshness and simulated route authority checks passed. |
| Endurance and longer replay | Candidate and Phase I endurance collections are in progress in separate guests. The 500-million-tick replay remains gated on release qualification. |
| Evidence audit | The report’s public synthetic forecast table, host validation counts, thresholds and supporting artifacts were checked against their receipts. The audit corrected the Phase I shifted 30 s ADE to 13.5 m. [Audit receipt](evidence/phase3/claim-audit.json) |

The host build manifests record identical runtime and model inputs and the Phase III validation-source fingerprint. The native deployment uses the verified, unchanged Phase II QNX binaries. [Windows manifest](evidence/phase3/windows-provenance.json), [WSL manifest](evidence/phase3/wsl-provenance.json)

Use a licensed and isolated guest with a dedicated `/data/nereus_phase3_*` deployment directory and SSH host-key verification. Stage `bin/`, `models/`, `visualization/`, `tests/parity/fixtures/` and `validation/` from the exact candidate build and public files. Compare staged binary and model hashes to the originating manifest before running the qualification checks. The commands below use placeholders for the dedicated guest and its credentials. Raw guest observations are retained under the repository’s Git-ignored development directory.

```text
cd /data/nereus_phase3_frozen
sh validation/qnx_target.sh regression evidence/regression
bin/nereus_validation_numerical 20261210 1024 0 vectors
bin/nereus_validation_replay 20261211 20000 3 100
```

From the host, run the supervisor probes with a fresh output directory for each arm. The first release run uses no stage instrumentation. The stress run includes both the intentional predictor workload and the existing fast neural path.

```text
python validation/phase3_qnx.py reset --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase3_frozen --out artifacts/scratch/phase3/reset-run --targets 6 --resets 100 --nominal 50 --window 5
python validation/phase3_qnx.py timing --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase3_frozen --out artifacts/scratch/phase3/timing-run --seconds 90 --targets 48
python validation/phase3_qnx.py timing --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase3_frozen --out artifacts/scratch/phase3/stress-run --seconds 45 --targets 48 --stress --stages
python validation/phase3_qnx.py fault --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase3_frozen --out artifacts/scratch/phase3/fault-run --targets 48
python validation/phase3_qnx.py endurance --ssh-target root@GUEST --hostname NAME --identity KEY --known-hosts HOST_KEYS --stage /data/nereus_phase3_frozen --out artifacts/scratch/phase3/endurance-run --targets 48 --seconds 86400
```

For the independent CPU-load comparison, cross-build `validation/cpu_load.cpp` with `q++ -Vgcc_ntox86_64_cxx -Wc,-std=c++20 -O2` and stage its executable as `validation-tools/cpu_load`. Repeat the timing command with `--external-load --stages --seconds 45` and a fresh output directory. The isolated observer collects only the publication arm in this configuration and uses the ordinary model path.

## Phase II development evidence

Phase II was the host development candidate. Its native qualification gates were evaluated in later phases. The implemented workload limit is 10,000 simulated contacts with up to 256 actively tracked, predicted and scored contacts. [Engineering results and open gates](../Validations.md) · [Platform disclosure and limitations](../KNOWN_LIMITATIONS.md)

| Receipt | What it establishes |
|---|---|
| [Windows](evidence/phase2/windows-provenance.json), [WSL](evidence/phase2/wsl-provenance.json) | Base commit, exact file hashes, runtime and validation fingerprints, build configuration, models and host binaries |
| [Windows regression](evidence/phase2/windows-gateway-ctest.txt), [WSL regression](evidence/phase2/linux-gateway-ctest.txt) | Complete Release CTest runs, including both public model parity fixtures, the live multiprocess pipeline and isolated fault recovery |
| [Windows resets](evidence/phase2/windows-reset-100/reset-summary.json), [WSL resets](evidence/phase2/wsl-reset-100/reset-summary.json) | All 200 simulated resets passed the 10 m gate on the history candidate. A further [Windows 12](evidence/phase2/windows-reset-gateway-12/reset-summary.json) and [WSL 12](evidence/phase2/wsl-reset-gateway-12/reset-summary.json) passed on the HTTP-stack candidate. Raw cycle traces are in each reset directory. |
| [Periodic collision arm](evidence/phase2/wsl-timing-gateway-90/periodic-timing.json), [publication arm](evidence/phase2/wsl-timing-gateway-90/publication-timing.json) | WSL response-time distributions on the HTTP-stack candidate. Raw telemetry, estimate, prediction and risk timestamps come from the same clock. A [prior comparison](evidence/phase2/wsl-timing-90/) ran the periodic arm first and overlapped part of a low-priority sanitizer test. |
| [Fault campaign](evidence/phase2/wsl-fault-256/fault-summary.json), [observed invariants](evidence/phase2/wsl-fault-256/observation-summary.json) | Three repeated combined failures and one neural suspension at 256 contacts. Includes recovery latency, authority checks and worker stage timing. The suspended worker required external resume. |
| [Stress timing and stage traces](evidence/phase2/wsl-timing-stress/), [Windows HMI](evidence/phase2/windows-hmi/diagnostics-summary.json) | Separate diagnostic timing with extra predictor CPU work and single-seed neural inference, plus HTTP state, static assets and event streaming on Windows Release. |
| [Initial mutation campaign](evidence/phase2/mutation/mutation.json), [survivor regression](evidence/phase2/mutation-survivor-retest/mutation.json) | 50 curated mutants with two equivalent time guards. The initial suite killed 43 of 48 valid non-equivalent mutations. The targeted checks killed all five initial survivors. |
| [Frozen calibration](evidence/phase2/calibration-frozen.json), [held-out scores](evidence/phase2/calibration-heldout.json) | Disjoint synthetic episode cohorts and frozen calibration parameters. The shifted short-horizon result remains below the declared 90% level. The shipped model bundle retains its original calibration. |

## Host reproduction

Run the commands from the repository root. The `BUILD` and `OUT` names stand for an actual build path and a fresh output directory. Use `windows-mingw-release` for Windows or `linux-release` for a Linux build, including WSL.

```text
cmake --preset <preset> -B BUILD -DNEREUS_RT_BUILD_VALIDATION=ON
cmake --build BUILD --parallel 3
ctest --test-dir BUILD --output-on-failure
python validation/provenance.py --build BUILD --environment HOST --out OUT/provenance.json
python validation/phase2_pipeline.py reset --build BUILD --out OUT/resets --resets 100 --nominal 50 --window 5
python validation/navigation_repeats.py --build BUILD --out OUT/navigation --repeats 5
python validation/navigation_repeats.py --build BUILD --out OUT/navigation-half-budget --repeats 5 --budget 0.5
python validation/phase2_pipeline.py timing --build BUILD --out OUT/timing --seconds 90 --targets 48
python validation/phase2_pipeline.py fault --build BUILD --out OUT/fault --targets 256
python validation/phase2_observations.py OUT/fault --conformance
python validation/phase2_pipeline.py diagnose --build BUILD --out OUT/hmi --seconds 24
python validation/phase2_observations.py OUT/hmi
python validation/validate.py differential --build BUILD --seed 20261211 --out OUT/differential --count 100000 --jobs 3
python validation/validate.py mutation --build BUILD --out OUT/mutation
```

The host launcher uses a fresh process namespace and checks the supervisor PID before using its API. The suspended-worker test is available on Linux. Native QNX uses a separately staged supervisor, model and HMI bundle on a licensed guest. The Phase I native deployment stays reserved for its own 24-hour soak. The public package includes the QNX runner and cross-build instructions. Native performance artifacts remain in the Git-ignored development directory. [Native reproduction](../Validations.md#reproduction-commands)

## Reproduce the calibration

The recorded [calibration replay](evidence/phase2/calibration-fit-windows.csv.gz) and [evaluation replay](evidence/phase2/calibration-evaluation-windows.csv.gz) can be passed directly to `calibration.py fit` and `calibration.py evaluate`. The script hashes their decompressed content and verifies episode separation. [Dataset and replay hashes](evidence/phase2/calibration-data-provenance.json)

Use the Phase I public dataset generator for both frozen partitions and the Phase II evaluator for replay. `PHASE_I_BUILD` identifies the archived Phase I source or executable in the development workspace. The sample unit for the confidence intervals is the episode. The scale fit uses `cal.bin` and freezes before evaluation on `test.bin` and `ood_test.bin`. The generator and evaluator executables can be run with an `.exe` suffix on Windows.

```text
PHASE_I_BUILD/nereus_validation_dataset --out-dir OUT/cal --train-ep 0 --val-ep 0 --cal-ep 176 --test-ep 0 --ood-ep 0 --seed 20261208 --full-dur --threads 2
BUILD/nereus_validation_prediction models OUT/cal OUT/cal-replay.csv cal
python validation/calibration.py fit OUT/cal-replay.csv --out OUT/calibration-frozen.json
PHASE_I_BUILD/nereus_validation_dataset --out-dir OUT/heldout --train-ep 0 --val-ep 0 --cal-ep 0 --test-ep 220 --ood-ep 132 --seed 20261208 --full-dur --threads 2
BUILD/nereus_validation_prediction models OUT/heldout OUT/test-replay.csv
python validation/calibration.py evaluate OUT/test-replay.csv --frozen OUT/calibration-frozen.json --out OUT/calibration-heldout.json
```

The evaluator reconstructs the recorded causal input fields, preserving the original model-input regime for the calibration comparison. Episode identities and dataset settings are deterministic. Inference duration depends on the replay environment. These results characterize synthetic forecasts. [Synthetic evaluation method](../Validations.md#griffith-prediction-accuracy)
