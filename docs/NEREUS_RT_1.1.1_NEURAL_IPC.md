# NEREUS RT v1.1.1 Windows neural IPC review

This candidate addresses availability and observability in the Windows simulator. The original reporter's logs, archive hash, hardware, power state and process exit codes were unavailable. The investigation reproduces two ways to get the same v1.1.0 symptom and identifies additional Windows failure paths from source.

## Root-cause evidence

| Suspected failure | Finding |
| --- | --- |
| Deadline on slower hardware | The tagged predictor spent up to 15 ms connecting and another 28 ms on inference IPC, without a shared cycle budget. An ordinary request asked for three seeds on every cycle, with no measured feedback. The published Windows ZIP actually ran the one seed present in its bundle. Its primary asset contains 108 tensors and no `a5_s42.*` or `a5_s101.*` tensors. The configuration also lacks the extra checkpoints. On the reference host, the authenticated archive delivered 224 nominal replies in the 24 s launch. Service compute p99 at the 8 s snapshot was 4.45 ms. This rules out a universal overload in the published binary and leaves hardware-dependent deadline misses plausible. |
| Outstanding RPCs, late replies and reconnects | v1.1.0 already closed its client pipe on an unsuccessful transaction and rejected mismatched response sequences. Suspending the neural worker for about 4 s produced 40 sampled Tier 3 `NEURAL_IPC_DOWN` frames, then Tier 4 returned on the same application instance after resume. The incident did not reproduce permanent sequence poisoning. The old service could still finish and attempt to send late work, while the predictor kept trying the same mode. Source review also found that the Windows listener could disconnect a client that connected at accept-timeout cancellation. |
| Missing or corrupt assets | Removing only the weights from a copy of the published ZIP produced 110 sampled Tier 3 `NEURAL_IPC_DOWN` frames across the run. The neural process remained alive and unready. Source inspection found that the service silently caught configuration loader errors, used fallback defaults and could continue with loaded weights. Tensor binding exceptions could exit the worker. The v1.1.0 status string distinguished none of these. |
| Startup and watchdog | The old predictor used pipe connectivity as its readiness test. The supervisor tracked PID and readiness timestamps separately, retried failed spawns without backoff, and treated a ready worker as having restored output on first startup even before a usable hybrid frame. It did not restart a live, slow worker in the suspension run. |
| Windows path and packaging | The published ZIP SHA-256 was `651f30a68c101a13bffc097811fed8db0042ff28bea2b1d510710f72b2b18f26`, matching the release metadata and the contents matched all hashes in `BUILD-INFO.json`. The archive contains seven executables, six model/config/manifest files, three offline HMI files, a PowerShell launcher and licence notices. PE imports use Windows system DLLs and Universal CRT API sets. The MinGW C++ runtime, GCC runtime and winpthreads are statically linked. An ASCII launch and a launch under a space/Unicode path both worked on the reference host, which has a UTF-8 ANSI code page. The old narrow argument/file APIs still depended on the host's code page. |
| CPU ISA, timers and power | The build used generic x64 instructions and contains no model backend dependency that requires AVX. Runtime inference runs the repository's C++ kernels. QPC measures elapsed time and overlapped I/O uses Windows waits. Wake-up and cancellation can outlast their requested waits under scheduling pressure. The candidate avoids an extra connection wait and makes no system timer or power changes. The test did not attribute the laptop failure to CPU ISA, timer resolution, power policy, or missing system DLLs. [Windows Sleep behavior](https://learn.microsoft.com/en-us/windows/win32/api/synchapi/nf-synchapi-sleep) · [Windows overlapped cancellation behavior](https://learn.microsoft.com/en-us/windows/win32/fileio/canceling-pending-i-o-operations) |

[Published v1.1.0 release](https://github.com/imag0/Nereus-RT/releases/tag/v1.1.0)

## Windows behavior in the candidate

- The predictor starts each 100 ms cycle with the existing estimator and physics path. Its neural window is at most 28 ms and ends at least 30 ms before the next nominal cycle boundary. The 30 ms reserve covers assembly, target work and publication. A ready service gets one non-waiting pipe-open attempt when needed. The predictor skips the RPC with less than 6 ms available.
- A model with three seeds starts in ensemble mode. One RPC timeout or sustained high ensemble latency lowers the preferred mode to one seed. An ensemble probe requires a 50-cycle hold, 20 consecutive fast single-seed replies and at least 25 ms available. A probe restores ensemble mode when its measured transaction consumes at most 75% of the budget. A model with only one seed stays in that mode while timely. Two single-seed timeouts trigger five skipped cycles, followed by bounded probes while physics supplies predictions. The existing OOD gate and the collision consumer's validity checks continue to apply.
- The worker publishes readiness only after verified asset loading and pipe bind. The supervisor checks process identity independently and backs off relaunches from 250 ms to 8 s after genuine exits or spawn failures. A model verification fault parks the worker with an explicit status. Re-extract the package and restart it to retry a repaired model. A slow request on a live process does not trigger a restart.
- Requests carry a sequence and an absolute QPC deadline. The service validates sender, payload length, sequence and deadline before inference. A timed-out or malformed transaction retires the client pipe. The server stops replying by the request deadline and discards requests that already expired when read. The predictor checks the frame CRC, message/payload sequence, sender, executed mode, numeric validity, service identity, input freshness and reset epoch. Every accepted reply belongs to the current input window. A fallback is computed from the current input when the neural result is unusable.
- The investigated asynchronous alternative was a bounded one-in-flight request overlapped with current-cycle work. It could hide some CPU cost, but its result would still need to arrive in the same input window and contract deadline. Applying a prior cycle's trajectory would require a separately defined and evaluated time-reanchoring and uncertainty policy. The candidate uses synchronous same-window acceptance, lower-cost neural work, and physics when even that work exceeds the budget. Windows remains a best-effort scheduler. The hard platform cancellation behavior is outside the predictor's application deadline contract.
- Windows packages use a wide command line, wide file paths and Unicode process creation independent of ANSI code page. The Windows supervisor supplies the resolved model manifest, config and weights. The worker checks the config and weights against the SHA-256 values in the manifest, then parses and initializes them. A config or manifest that fails verification switches the other Windows workers to built-in physics defaults. Tier 3 then reports `Default_Physics_IMEX` and sets the uncalibrated flag. With a verified config and missing weights, Tier 3 uses the packaged physics profile. The archive checksum is the distribution integrity reference.
- Windows shared-memory ABI is 8. Use the executables from the same package and a fresh namespace. Linux and native QNX retain the existing ABI 7, neural scheduling and IPC timing paths. The review does not modify model tensors, collision algorithms or the scheduler's target-priority rules.

## Engineering diagnostics

The Engineering tab and `GET /api/state` provide the neural readiness and actual output mode, the last requested mode, the current budget, worker p50/p95/p99, timeout and reconnection counts, consecutive failures, watchdog restarts, resolved file paths, and the sequence and age of the last published Tier 4 prediction. The supervisor logs state and mode changes plus periodic summaries. The worker latency window includes completed inference that missed its deadline. IPC timeouts and skipped requests have independent counters.

| Diagnostic | Action or meaning |
| --- | --- |
| `NEURAL_SERVICE_STARTING` | Model initialization or pipe bind is pending for the identified process. |
| `NEURAL_PROCESS_EXITED`, `NEURAL_PROCESS_LAUNCH_FAILED` | Check the supervisor log for the process exit code or Win32 launch error. The supervisor retries with backoff. |
| `NEURAL_MODEL_LOAD_FAILED` | The state identifies the manifest, config, weights, or initialization failure. Compare the resolved paths and restore the original package files. |
| `NEURAL_IPC_CONNECT_FAILED`, `NEURAL_IPC_DISCONNECTED` | The ready worker's pipe could not be opened or the transaction disconnected. A future cycle retries. |
| `NEURAL_INFERENCE_TIMEOUT`, `NEURAL_COMPUTE_BUDGET_EXCEEDED` | One request expired or the current cycle withheld a request to protect publication. Check latency, budget and active mode. |
| `NEURAL_RESPONSE_INVALID`, `NEURAL_INPUT_EXPIRED` | The reply failed the frame or inference contract, or the input expired or changed epoch before it could be used. |

A runtime drop from three seeds to one is identified by `SINGLE_SEED_UNVALIDATED_FOR_ENSEMBLE`. The public package's native capability is one seed. Its existing synthetic calibration and previously reported shifted undercoverage apply to that original profile. The test ensemble clones one set of tensors with distinct seed keys to exercise all three evaluations. It provides timing and control-flow evidence only.

## Measured results

The Windows runs used build 26200 on a Ryzen 9 7945HX, the Release build, the port-approach scenario and six simulated contacts. Inference times below are worker elapsed times and include late completions. Mode counts are published Tier 4 ensemble, Tier 4 single and Tier 3 physics cycles at the end of sampling. Every ten cycles represent about one second in a mode.

| Windows validation profile | Inference p50 / p95 / p99 | Ensemble / single / physics cycles | IPC timeouts | Reconnects | Restarts |
| --- | ---: | ---: | ---: | ---: | ---: |
| Three-seed fixture, nominal | 5.21 / 5.82 / 9.14 ms | 30 / 0 / 0 | 0 | 0 | 0 |
| Delayed worker startup, 3.3 s | 4.07 / 4.33 / 4.44 ms | 0 / 26 / 14 | 0 | 0 | 0 |
| 36 ms delay on every ensemble request | 4.09 / 4.28 / 41.34 ms | 0 / 68 / 2 | 2 | 2 | 0 |
| 36 ms delay on the first ensemble request | 4.18 / 5.42 / 12.24 ms | 20 / 49 / 1 | 1 | 1 | 0 |
| 72 ms delay on every single-seed request | 76.12 / 80.28 / 82.30 ms | 0 / 0 / 50 | 10 | 9 | 0 |
| Worker terminated during Tier 4 | 4.18 / 5.39 / 5.51 ms | 0 / 57 / 3 | 0 | 1 | 1 |
| Four seconds of contention on one shared logical CPU | 5.76 / 24.11 / 26.08 ms | 30 / 49 / 1 | 1 | 1 | 0 |

- In the delayed ensemble runs, hybrid resumed on the next cycle, about 77–79 ms after publication of a timeout fallback. After a single late response, the ensemble returned following the five-second hold. Under sustained single-seed overload, 40 probes were skipped and the worker completed 11 requests whose replies were dropped across the full trace.
- Worker termination recovered to a valid Tier 4 publication in 294 ms in this run. Missing weights, corrupt weights, altered configuration and malformed manifest stayed in Tier 3 after warm-up, with zero Tier 4 successes and zero watchdog restarts.
- Every case had zero measured predictor execution-duration misses. The largest sampled publication gap was 127.62 ms. All post-warm-up observations had current, valid ownship output and six assessed contacts. Collision publication sequence continued to advance under slow inference and while the worker was down.
- The Windows validation suite passed 12 checks, Alpine WSL passed 11, and the native QNX 8 VMware runner passed 11, including its 100-iteration resource-manager lifecycle check. The Windows and WSL parity tests and the native fixture passed for both public models. In a paired 100-step run using the published Windows CLI and the candidate CLI, the reported first-contact nonlinear CPA matched to the printed precision for GRIFFITH (15.3583 m) and the Open Synthetic Baseline (19.5059 m). These are simulator regressions on selected fixtures. The reduced-seed and fallback profiles change model availability and do not establish trajectory accuracy under new operating conditions.

## Reproduction

On a Windows MinGW-w64 checkout, build with validation enabled and run the suites.

```powershell
cmake -S . -B build/win-validation -G Ninja -DCMAKE_BUILD_TYPE=Release -DNEREUS_RT_BUILD_VALIDATION=ON
cmake --build build/win-validation --parallel 8
ctest --test-dir build/win-validation --output-on-failure
python validation/windows_neural_reliability.py --build build/win-validation --out build/neural-reliability
```

The Python runner records per-request service traces, API samples, inference percentiles, deadline misses, collision-publication spans, watchdog recovery and sampled seconds per mode. It checks every observed Tier 4 sample against a reply with the same prediction sequence. Delay hooks are compiled only in a validation build. The optional `--baseline` argument points to an extracted v1.1.0 package for a clean nominal comparison.

Build the Windows review ZIP, extract into a separate directory and run the packaged smoke check.

```powershell
.\deployment\host\build_windows_review.ps1 -OutputDirectory out/windows-review
Expand-Archive -LiteralPath out/windows-review/NEREUS-RT-v1.1.1-review-windows-x64.zip -DestinationPath out/extracted
python validation/windows_neural_reliability.py --release out/extracted/NEREUS-RT-v1.1.1-review-windows-x64 --out build/package-verification
```

The package check verifies the file hashes and launches the production PowerShell script three times from a temporary Unicode directory with a system-only `PATH`. It validates the HTML, JavaScript and stylesheet responses and waits for each supervisor to stop.

## Remaining verification

- Reproduce the original reporter's failure with their v1.1.0 archive SHA-256, Windows build, CPU model, power state, resolved asset paths, and worker exit/diagnostic data. Retest the candidate on that laptop.
- Sample older Intel and AMD x64 laptops running supported Windows 10 or 11, including a non-UTF-8 system code page, battery and AC, sustained thermal or CPU load, and suspend/resume. The package checks and local Windows measurements cover one AMD Ryzen 9 7945HX host.
- Keep sample distributions and maximum publication gaps separate from guarantees. The new fault profiles cover six simulated contacts and short runs. Longer profiles with 48–256 contacts and independent laptop timing are still required for broader claims.
- The regression parity and simulator fixtures do not establish changed accuracy or coverage on real vessel data. A genuine three-seed release would need separately sourced, calibrated assets and a comparative evaluation of its reduced-seed output. The new Windows package is a review candidate.
