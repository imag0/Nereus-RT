"""Record file-level SHA-256 provenance for a NEREUS runtime and test build."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess


ROOT = Path(__file__).resolve().parents[1]
RUNTIME_DIRS = {"cmake", "include", "models", "platform", "src", "visualization"}
VALIDATION_DIRS = {"benchmarks", "tests", "tools", "validation"}
CONFIG_NAMES = {"CMakeLists.txt", "CMakePresets.json"}


def sha256(file):
    result = hashlib.sha256()
    with file.open("rb") as stream:
        for block in iter(lambda: stream.read(1 << 20), b""):
            result.update(block)
    return result.hexdigest()


def digest(files):
    manifest = "".join(f"{checksum}  {name}\n" for name, checksum in sorted(files.items()))
    return hashlib.sha256(manifest.encode("utf-8")).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True)
    parser.add_argument("--environment", required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cache = (args.build / "CMakeCache.txt").read_text(encoding="utf-8")
    fields = dict(re.findall(r"(?m)^([^/:\n]+):[^=\n]+=(.*)$", cache))
    candidates = subprocess.check_output(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=ROOT)
    runtime, validation = {}, {}
    for path in sorted(set(filter(None, candidates.decode("utf-8").split("\0")))):
        parts = path.split("/")
        if path in CONFIG_NAMES or parts[0] in RUNTIME_DIRS:
            runtime[path] = sha256(ROOT / path)
        elif parts[0] in VALIDATION_DIRS and parts[:2] != ["validation", "evidence"]:
            validation[path] = sha256(ROOT / path)
    binaries = {file.name: sha256(file) for file in sorted(args.build.glob("nereus*")) if file.is_file()}
    if not binaries or not runtime or not validation:
        raise ValueError("missing candidate runtime, validation source or build artifacts")
    compiler_configs = list((args.build / "CMakeFiles").glob("*/CMakeCXXCompiler.cmake"))
    compiler_config = max(compiler_configs, key=lambda p: p.stat().st_mtime).read_text(encoding="utf-8")
    version = {key.lower(): re.search(rf'set\(CMAKE_CXX_COMPILER_{key} "([^"]*)"\)', compiler_config)[1]
               for key in ("ID", "VERSION")}
    keys = ("CMAKE_BUILD_TYPE", "CMAKE_CXX_FLAGS", "CMAKE_CXX_FLAGS_RELEASE", "CMAKE_GENERATOR",
            "NEREUS_RT_BUILD_VALIDATION", "NEREUS_RT_BUILD_TESTS", "NEREUS_RT_BUILD_BENCHMARKS")
    report = dict(base_commit=subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip(),
                  environment=args.environment, compiler=version, compiler_config={k: fields[k] for k in keys},
                  runtime_sha256=digest(runtime), validation_sha256=digest(validation),
                  models={k: v for k, v in runtime.items() if k.startswith("models/")}, runtime=runtime,
                  validation=validation, binaries=binaries)
    args.out.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
