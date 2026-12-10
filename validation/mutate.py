"""Compile and evaluate curated, single-edit mutants in a temporary source copy."""

import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from collections import Counter, defaultdict


DYNAMICS = "src/dynamics/se2_physics.cpp"
COLLISION = "src/collision/risk_engine.cpp"
SCHEDULER = "src/scheduler/risk_adaptive_scheduler.cpp"
PREDICTION = "src/prediction/trajectory_engine.cpp"
SENSOR = "src/estimation/ekf_do.cpp"
WIRE = "src/ipc/wire_codec.cpp"
PUBLICATION = "include/nereus_rt/ipc.hpp"
TYPES = "include/nereus_rt/types.hpp"
MUTANTS = [
    ("wrap_reverse", DYNAMICS, "if (r < 0.0) r +=", "if (r > 0.0) r +="),
    ("angle_half_period", DYNAMICS, "std::fmod(x + kPi, 2.0 * kPi)", "std::fmod(x + kPi, kPi)"),
    ("omit_sway_east", DYNAMICS, "nu_uv[0] * s + nu_uv[1] * c", "nu_uv[0] * s"),
    ("reverse_body_sway", DYNAMICS, "vel_en[0] * c - vel_en[1] * s", "-vel_en[0] * c + vel_en[1] * s"),
    ("reverse_midpoint_turn", DYNAMICS, "double theta = r_b * dt;", "double theta = -r_b * dt;"),
    ("use_left_endpoint", DYNAMICS, "0.5 * (nu_prev[0] + nu_next[0])", "nu_prev[0]"),
    ("halve_solve_component", DYNAMICS, "return {y0 * s0, y1 * s1, y2 * s2};", "return {y0 * s0, 0.5 * y1 * s1, y2 * s2};"),
    ("reverse_cpa_projection", COLLISION, "double tcpa = -(de0", "double tcpa = +(de0"),
    ("halve_cpa_horizon", COLLISION, "clamp_val(tcpa, 0.0, static_cast<double>(kHorizonSteps))",
     "clamp_val(tcpa, 0.0, static_cast<double>(kHorizonSteps) / 2.0)"),
    ("invert_closest_sample", COLLISION, "if (dist < best_dist)", "if (dist > best_dist)"),
    ("invert_intrusion_probability", COLLISION, "normal_cdf((dom_r - dist) / los_std)",
     "normal_cdf((dist - dom_r) / los_std)"),
    ("reverse_cv_east", PREDICTION, "win.x0[0] + win.ve0_fd * t", "win.x0[0] - win.ve0_fd * t"),
    ("remove_risk_escalation", SCHEDULER, "if (raw_v > eff_v)", "if (raw_v < eff_v)"),
    ("drop_urgent_refresh", SCHEDULER, "|| period_due || starvation_due", "|| (period_due && starvation_due)"),
    ("target_covariance_sign", PREDICTION, "res.cov_xy[s * 4 + 0] = var;", "res.cov_xy[s * 4 + 0] = -var;"),
    ("accept_missing", SENSOR, "obs.present && obs.valid", "obs.valid"),
    ("accept_invalid_flag", SENSOR, "obs.present && obs.valid", "obs.present"),
    ("accept_nonfinite_acquisition", SENSOR, " && std::isfinite(obs.acquisition_s)", ""),
    ("accept_nonfinite_receipt", SENSOR, " && std::isfinite(obs.receipt_s)", ""),
    ("accept_reordered_acquisition", SENSOR, "obs.acquisition_s <= obs.receipt_s && ", ""),
    ("accept_future_receipt", SENSOR, " && now_s >= obs.receipt_s", ""),
    ("ignore_receipt_expiration", SENSOR, "now_s - obs.receipt_s <= ttl_s && ", ""),
    ("ignore_acquisition_expiration", SENSOR, " && now_s - obs.acquisition_s <= ttl_s * 2.0", ""),
    ("accept_nonfinite_measurement", SENSOR, "!std::isfinite(obs.value[i]) || ", ""),
    ("accept_nonfinite_variance", SENSOR, "!std::isfinite(obs.variance[i]) || ", ""),
    ("accept_negative_variance", SENSOR, " || obs.variance[i] < 0.0", ""),
    ("ignore_terminal_sensor_dimension", SENSOR, "i < dimensions; ++i", "i + 1 < dimensions; ++i"),
    ("ignore_wire_message_type", WIRE, "header.msg_type != static_cast<uint16_t>(MsgType::NEURAL_INFER_RESP) ||", "false ||"),
    ("ignore_wire_header_seq", WIRE, "header.seq != expected_seq || ", ""),
    ("ignore_wire_response_seq", WIRE, "response.seq != expected_seq || ", ""),
    ("ignore_wire_payload_size", WIRE, "header.payload_bytes != sizeof(response) ||", "false ||"),
    ("allow_undefined_neural_status", WIRE, "response.ok != 1", "response.ok == 0"),
    ("accept_negative_ood_gate", WIRE, "response.ood_gate >= 0.0 && ", ""),
    ("accept_ood_gate_above_one", WIRE, " && response.ood_gate <= 1.0", ""),
    ("accept_nonfinite_ood_distance", WIRE, "!std::isfinite(response.ood_dk)", "false"),
    ("skip_relaxed_trajectory_validation", WIRE, "finite(response.a5_relax_traj) && ", ""),
    ("skip_primary_trajectory_validation", WIRE, " && finite(response.a5_traj)", ""),
    ("skip_blend_weight_validation", WIRE, "finite(response.b3_weights) && ", ""),
    ("skip_covariance_validation", WIRE, "finite(response.het_cov) &&", "true &&"),
    ("skip_plan_response_validation", WIRE, "(!response.e4_op_used || finite(response.e4_op_traj)) &&", "true &&"),
    ("skip_steering_response_validation", WIRE, "(!response.c4_used || finite(response.c4_fc4))", "true"),
    ("treat_zero_generation_as_published", PUBLICATION, "before == 0 || (before & 1ULL)", "before & 1ULL"),
    ("treat_odd_generation_as_published", PUBLICATION, "before == 0 || (before & 1ULL)", "before == 0"),
    ("leave_replacement_publication_odd", PUBLICATION, "writing + 1, __ATOMIC_RELEASE", "writing, __ATOMIC_RELEASE"),
    ("treat_missing_timestamp_as_fresh", TYPES, "timestamp != 0 && ", ""),
    ("treat_deadline_boundary_as_stale", TYPES, "now - timestamp <= kLiveDataMaxAgeNs", "now - timestamp < kLiveDataMaxAgeNs"),
    ("treat_expired_timestamp_as_fresh", TYPES, " && now - timestamp <= kLiveDataMaxAgeNs", ""),
    ("reverse_history_heading_interpolation", PREDICTION, "older.psi + alpha *", "older.psi - alpha *"),
    ("use_newer_history_wind_discretely", PREDICTION, "std::lerp(older.wind_en[i], newer.wind_en[i], alpha)", "newer.wind_en[i]"),
    ("drop_fractional_motion_support", PREDICTION, "clamp_val(history_s + 1.0 - lag, 0.0, 1.0)", "std::floor(clamp_val(history_s + 1.0 - lag, 0.0, 1.0))"),
]


def run(root, output, only=()):
    if only and set(only) - {mutant[0] for mutant in MUTANTS}:
        raise ValueError("unrecognized mutant selector")
    results = []
    groups = defaultdict(Counter)
    equivalent = {
        # With finite now and TTL, the paired age and ordering checks reject
        # every NaN and infinity even if either explicit isfinite is removed.
        "accept_nonfinite_acquisition", "accept_nonfinite_receipt",
    }
    with tempfile.TemporaryDirectory(prefix="nereus-validation-mutants-") as work:
        source = Path(work) / "source"
        build = Path(work) / "build"
        source.mkdir()
        for folder in ("include", "src", "platform", "validation", "tools", "tests"):
            shutil.copytree(root / folder, source / folder, ignore=shutil.ignore_patterns("__pycache__", "evidence"))
        shutil.copy2(root / "CMakeLists.txt", source / "CMakeLists.txt")
        with (output / "mutation-build.txt").open("wb") as file:
            subprocess.run(["cmake", "-S", str(source), "-B", str(build), "-G", "Ninja",
                            "-DCMAKE_BUILD_TYPE=Release", "-DNEREUS_RT_BUILD_VALIDATION=ON",
                            "-DNEREUS_RT_BUILD_BENCHMARKS=OFF", "-DNEREUS_RT_BUILD_TESTS=ON"],
                           stdout=file, stderr=subprocess.STDOUT, check=True)
            args = {"nereus_validation_numerical": ["20261210", "4096"],
                    "nereus_validation_replay": ["20261210", "4096", "2"],
                    "nereus_validation_sensor": [], "nereus_rt_unit_tests": []}
            compile_targets = ["cmake", "--build", str(build), "--parallel", "3", "--target"]
            subprocess.run(compile_targets + list(args), stdout=file, stderr=subprocess.STDOUT, check=True)

            def execute(targets):
                suffix = ".exe" if os.name == "nt" else ""
                return [subprocess.run([str(build / (name + suffix)), *args[name]], cwd=root,
                                       capture_output=True, timeout=30) for name in targets]

            baseline = execute(args)
            if any(test.returncode for test in baseline):
                raise RuntimeError("mutation baseline did not pass")
            for index, (name, path, old, new) in enumerate(MUTANTS):
                if only and name not in only:
                    continue
                file_path = source / path
                original = file_path.read_text(encoding="utf-8")
                row = dict(name=name, file=path, original=old, mutated=new, classification="invalid")
                targets = (["nereus_validation_sensor"] if path == SENSOR else
                           ["nereus_rt_unit_tests"] if index >= 15 else
                           ["nereus_validation_numerical", "nereus_validation_replay"])
                if original.count(old) != 1:
                    row["reason"] = "anchor is missing or ambiguous"
                    results.append(row)
                    continue
                try:
                    file_path.write_text(original.replace(old, new), encoding="utf-8")
                    file.write(f"\n{name}\n".encode())
                    file.flush()
                    built = subprocess.run(compile_targets + targets, stdout=file, stderr=subprocess.STDOUT, timeout=200)
                    if built.returncode != 0:
                        row["reason"] = "compile failed"
                    else:
                        runs = execute(targets)
                        row["exit_codes"] = [test.returncode for test in runs]
                        row["first_counterexamples"] = [
                            test.stderr.decode(errors="replace").splitlines()[:5] for test in runs
                        ]
                        if any(test.returncode and (test.returncode == 1 or b"CHECK FAILED" in test.stderr)
                               for test in runs):
                            row["classification"] = "killed"
                        elif any(test.returncode for test in runs):
                            row["reason"] = "unexpected process exit"
                        elif name in equivalent:
                            row["classification"] = "equivalent"
                            row["reason"] = "paired age and ordering checks already exclude non-finite times with a finite clock and TTL"
                        else:
                            row["classification"] = "survived"
                except subprocess.TimeoutExpired as failure:
                    row["classification"] = "timed_out"
                    row["reason"] = f"command exceeded {failure.timeout}s"
                finally:
                    file_path.write_text(original, encoding="utf-8")
                results.append(row)

    counts = Counter(r["classification"] for r in results)
    for row in results:
        groups[row["file"]][row["classification"]] += 1
    kills, survivors = counts["killed"], counts["survived"]
    score = kills / (kills + survivors) if kills + survivors else None
    summary = dict(generated=len(results), valid=kills + survivors, killed=kills, survived=survivors,
                   equivalent_identified=counts["equivalent"], invalid=counts["invalid"],
                   timed_out=counts["timed_out"], score=score, by_source=groups, mutants=results)
    (output / "mutation.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return int(score is None or score <= .95 or summary["invalid"] > 0 or summary["timed_out"] > 0)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--only", nargs="+", default=[])
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    raise SystemExit(run(Path(__file__).resolve().parents[1], args.out, args.only))
