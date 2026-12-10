"""Compare portable numerical vectors from two real executable builds."""

import argparse
import csv
from itertools import zip_longest
import json
import math
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cases = fields = 0
    maxima = {}
    failures = []
    budget = {"abs": 3e-8, "rel": 1e-10}
    with args.reference.open(newline="") as reference, args.candidate.open(newline="") as candidate:
        for left, right in zip_longest(csv.reader(reference), csv.reader(candidate)):
            if not left or not right or left[0] != right[0] or len(left) != len(right):
                raise ValueError("vector files disagree on fixture identities or record lengths")
            cases += 1
            for field, (raw_a, raw_b) in enumerate(zip(left[1:], right[1:]), 1):
                a, b = float(raw_a), float(raw_b)
                fields += 1
                difference = abs(a - b)
                key = f"family_{int(left[0]) % 4}_column_{field}"
                maxima[key] = max(maxima.get(key, 0), difference)
                if not math.isclose(a, b, abs_tol=budget["abs"], rel_tol=budget["rel"]):
                    failures.append([left[0], field, a, b])
    if not cases:
        raise ValueError("no fixtures found")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(dict(cases=cases, fields=fields, maxima_abs=maxima,
        tolerance=budget, failures=failures), indent=2) + "\n", encoding="utf-8")
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
