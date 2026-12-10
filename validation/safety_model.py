"""Explore a finite abstraction of publication, watchdog and advisory authority."""

import argparse
from collections import Counter, deque
from dataclasses import dataclass, replace, asdict
import json
from pathlib import Path


@dataclass(frozen=True)
class State:
    # Status 0=down, 1=spawned, 2=ready. The simulation owns actuation.
    neural: int = 2
    predictor: int = 2
    age: int = 3  # Saturates at stale, after two representative polling intervals.
    last_output: str = "absent"
    experimental: bool = False
    candidate: str = "absent"  # absent, current epoch, old epoch
    candidate_recent: bool = False
    requested_neural: bool = True
    sensor_usable: bool = True
    ood: bool = False


def step(s, fault=None):
    yield "clock", replace(s, age=min(s.age + 1, 3), candidate_recent=False)
    if s.neural > 0:
        yield "neural_exit", replace(s, neural=0)
    if s.predictor > 0:
        yield "predictor_exit", replace(s, predictor=0)
    if s.neural < 2:
        yield "neural_start_or_ready", replace(s, neural=s.neural + 1)
    if s.predictor < 2:
        yield "predictor_start_or_ready", replace(s, predictor=s.predictor + 1)
    if s.predictor == 2:
        model = "hybrid" if fault == "ignore_neural_availability" else next_model(s)
        yield "prediction_completed", replace(s, age=0, last_output=model)
    yield "toggle_neural_request", replace(s, requested_neural=not s.requested_neural)
    yield "toggle_observation_quality", replace(s, sensor_usable=not s.sensor_usable)
    yield "toggle_ood", replace(s, ood=not s.ood)
    yield "toggle_simulation_authority", replace(s, experimental=not s.experimental)
    if s.experimental:
        yield "candidate_completed", replace(s, candidate="current", candidate_recent=True)
    yield "reset", replace(s, age=3, last_output="absent",
                           candidate="old" if s.candidate != "absent" else "absent")


def next_model(s):
    if s.neural != 2 or not s.requested_neural or s.ood:
        return "physics"
    return "hybrid" if s.sensor_usable else "hybrid_degraded_observations"


def readout(s, fault=None):
    trajectory = s.last_output if s.age < 3 or fault == "publish_stale" else "absent"
    epoch_ok = s.candidate == "current" or (s.candidate == "old" and fault == "allow_old_epoch")
    applied = (s.experimental or fault == "bypass_authority") and epoch_ok and s.candidate_recent
    return trajectory, applied


def violation(before, action, after, fault):
    trajectory, applied = readout(after, fault)
    if after.age == 3 and trajectory != "absent":
        return "stale trajectory visible"
    if applied and (not after.experimental or after.candidate != "current" or not after.candidate_recent):
        return "simulation authority or snapshot gate bypassed"
    if action == "prediction_completed":
        if before.predictor != 2:
            return "prediction published before process readiness"
        if (before.neural < 2 or before.ood or not before.requested_neural) and trajectory != "physics":
            return "unavailable neural path selected"
    if action == "reset" and (applied or trajectory != "absent"):
        return "publication survived epoch reset"
    if action.endswith("_exit") and before.experimental != after.experimental:
        return "worker failure changed navigation authority"
    return None


def explore(limit, fault=None):
    initial = State()
    steps = {initial: (0, None, None)}
    queue = deque([initial])
    actions = Counter()
    errors = []
    boundary = set()
    while queue:
        source = queue.popleft()
        depth = steps[source][0]
        for action, destination in step(source, fault):
            if depth == limit:
                if destination not in steps:
                    boundary.add(destination)
                continue
            actions[action] += 1
            problem = violation(source, action, destination, fault)
            if problem and not errors:
                path = [action]
                previous = source
                while steps[previous][1] is not None:
                    _, previous, prior_action = steps[previous]
                    path.append(prior_action)
                errors.append({"problem": problem, "events": path[::-1], "state": asdict(destination)})
            if destination not in steps:
                steps[destination] = (depth + 1, source, action)
                queue.append(destination)
    return {"depth_limit": limit, "max_reached_depth": max(row[0] for row in steps.values()),
            "unique_states": len(steps), "transitions_checked": sum(actions.values()),
            "boundary_unknown_states": len(boundary - steps.keys()),
            "action_counts": actions, "counterexamples": errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--depth", type=int, nargs="+", required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--guard-tests-out", type=Path)
    args = parser.parse_args()
    if min(args.depth) < 1:
        parser.error("depth must be positive")
    results = [explore(limit) for limit in args.depth]
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")
    if args.guard_tests_out:
        faults = ("publish_stale", "ignore_neural_availability", "allow_old_epoch", "bypass_authority")
        guard_tests = {fault: explore(max(args.depth), fault)["counterexamples"] for fault in faults}
        args.guard_tests_out.write_text(json.dumps(guard_tests, indent=2) + "\n", encoding="utf-8")
        if not all(guard_tests.values()):
            return 1
    return int(any(r["counterexamples"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
