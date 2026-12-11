# NEREUS RT v1.1.1 — Neural Reliability & HELMFISH ECO

The Windows simulator adjusts neural inference to its prediction budget, recovers interrupted named-pipe connections and rejects late or invalid replies. Physics continues to provide a current prediction when the neural result is unavailable. Engineering shows the actual inference mode, worker readiness, latency, timeouts, reconnects and model verification status. The Windows launcher and workers support Unicode paths and verify the packaged GRIFFITH assets.

HELMFISH ECO can reuse a recently verified no-action plan during eligible low-risk navigation. HELMFISH restores full planning under the selected search profile when a fresh check is required. Collision assessment and COLREG evaluation continue at their existing cadence. The simulator starts in Strategic avoidance with ECO enabled and the Auto search profile. The ECO toggle and search profile are independent.

Download and extract the [Windows x64 ZIP](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/NEREUS-RT-v1.1.1-windows-x64.zip) or [Linux x64 tarball](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/NEREUS-RT-v1.1.1-linux-x64.tar.gz). Check [SHA256SUMS.txt](https://github.com/imag0/Nereus-RT/releases/download/v1.1.1/SHA256SUMS.txt) and follow the included launcher instructions. Use all executables from the same package. Shared-memory ABI is 10 on Windows and 9 on Linux and QNX. The public GRIFFITH model retains its single seed and existing model parameters.

Validation covers controlled simulator workloads. Measured timing varies with hardware and load, and ECO savings depend on scenario eligibility. QNX runs from source with a separately obtained SDK. [Validation](Validations.md#v111-release-validation) · [Windows neural IPC](docs/NEREUS_RT_1.1.1_NEURAL_IPC.md) · [HELMFISH ECO](docs/HELMFISH_ECO.md) · [Known limitations](KNOWN_LIMITATIONS.md)

## NEREUS RT v1.1.0 | Engineering & Reliability Update

NEREUS RT v1.1.0 brings together five engineering validation and hardening campaigns. It improves how the simulator shares predictions with collision assessment, strengthens service recovery and native QNX lifecycle behavior, and publishes reproducible scientific evidence.

**Conditionally qualified for the audited simulator profiles.** NEREUS RT is an uncertified, simulation-only research prototype. Native QNX validation ran in VMware. The separately deployed Phase IV candidate retains its original build and evidence.

## Performance breakthrough

Collision assessment now uses bounded polling for new prediction publications. The matched Phase II WSL2 runs used 48 simulated contacts.

| Response-time measure | Independent periodic processing | Bounded publication polling | Reduction |
| --- | ---: | ---: | ---: |
| Nominal telemetry-to-risk P99 | 106.21 ms | **34.73 ms** | 67.3% |
| Controlled-stress telemetry-to-risk P99 | 99.27 ms | **14.24 ms** | 85.7% |
| Nominal median prediction-to-collision handoff | 79.65 ms | **2.90 ms** | 96.4% |

Summed worker CPU use did not increase in either measured pair. Phase IV paired runs reproduced the publication handoff improvement on the native QNX profiles tested. The host figures describe those sampled workloads, and native quantitative measurements remain outside the public release. [Timing methods and figures](https://github.com/imag0/Nereus-RT/tree/v1.1.0/docs/media/research)

## Engineering improvements

- Time-aligned prediction history reduces simulator reset discontinuities. The original 10 m regression threshold remains in place.
- IPC accounts for transaction-wide deadlines. Prediction freshness gates and estimator input validation reject stale or invalid inputs.
- The supervisor HTTP thread has explicit POSIX stack sizing, correcting the overflow observed in the WSL test.
- HELMFISH includes targeted simulator planner stability and route recovery fixes. Experimental avoidance remains opt-in.
- Native QNX changes cover bounded resource-manager shutdown, independent deployment namespaces, and coherent diagnostic snapshots. The Phase V fixture verified denial of physical-memory mapping for the inspected supervisor and five workers.
- The six-process runtime uses shared-memory ABI 7. The public GRIFFITH 1.0 and Open Synthetic Baseline models retain their Phase V bytes.

## Validation and verification

| Campaign | Verified result |
| --- | --- |
| Phase I portable replay | 100 million simulated ticks across one million seeded encounters in the longer campaign |
| Phase I numerical validation | One million independent differential cases and one million property evaluations on the same input population |
| Phase I abstract safety model | 8,064 reachable states and 76,608 transitions explored to closure |
| Phase II mutation testing | All 48 curated non-equivalent mutants detected across the initial test and survivor retest |
| Phase V standard regression | 11 of 11 each on Windows, Alpine Linux on WSL2, and native QNX |
| Phase V native faults and lifecycle | 13 of 13 integrated QNX fault profiles, 100 of 100 resource-manager cycles, and 100 of 100 supervisor cycles |
| Phase V portable parity and replay | 3,328 numerical fields within predefined tolerances across all three environments, with an identical replay digest over two million ticks per environment |

Historical failures and build-specific results remain in the validation report. Known limitations include constrained planner search, latency tails under contention, broader shared-memory concurrency verification, and undercoverage on shifted synthetic inputs. Full operational qualification and real-vessel validation remain open. [Engineering validation](https://github.com/imag0/Nereus-RT/blob/v1.1.0/Validations.md) · [Public evidence](https://github.com/imag0/Nereus-RT/blob/v1.1.0/validation/PUBLIC_EVIDENCE.md) · [Known limitations](https://github.com/imag0/Nereus-RT/blob/v1.1.0/KNOWN_LIMITATIONS.md)

## Downloads and source

- **Windows x86-64** · Extract the ZIP and run `launch_demo.ps1` with PowerShell.
- **Linux x86-64** · Extract the tarball and run `./launch_demo.sh`.
- **Integrity** · Compare the archive's SHA-256 with `SHA256SUMS.txt`.

Each host archive includes the runtime, public models, the offline browser interface, launch instructions, and licence notices. For QNX Neutrino 8.0, build from the corresponding source with a separately obtained, licensed QNX SDP. [Corresponding source and build instructions](https://github.com/imag0/Nereus-RT/tree/v1.1.0) · [QNX guide](https://github.com/imag0/Nereus-RT/blob/v1.1.0/docs/QNX_INTEGRATION.md)

## Source provenance

The packaged host binaries are new builds from the v1.1.0 tag. The tag is based on the reviewed Phase V publication `f0b79658244613d0d71a3d39ab0591b33c46546885d92bd451c25c29ba5a4894`. The CMake project version is the only change in the frozen runtime file set. The archived Phase V qualification fingerprint identifies the earlier build. The package source fingerprint includes the version metadata.

| Runtime manifest | SHA-256 |
| --- | --- |
| Audited Phase V | `adb8211323b3a8ee6e76e215e8128d861935d1a41c7d594202787c1ad6873806` |
| v1.1.0 package source | `6d86ff1619e2aef14ed4fe2b48bec1fe49b388adb1b30fe6e49e43ccf5d43ff3` |

Released under AGPL-3.0. [Licence](https://github.com/imag0/Nereus-RT/blob/v1.1.0/LICENSE) · [v1.0.0 release archive](https://github.com/imag0/Nereus-RT/releases/tag/v1.0.0) · [Demonstration video](https://www.youtube.com/watch?v=P8Og0WxlcsQ) · [QNX Global Hackathon submission](https://devpost.com/software/nereus-rt)
