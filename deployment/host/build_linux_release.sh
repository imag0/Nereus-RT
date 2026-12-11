#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
cd "$root"
out=${1:-"$root/out/release"}
jobs=${2:-8}
version=$(sed -n 's/^project(NEREUS_RT VERSION \([0-9.]*\) LANGUAGES CXX)$/\1/p' CMakeLists.txt)
test -n "$version"
name=NEREUS-RT-v$version-linux-x64
case $(g++ -dumpmachine) in
    x86_64*-linux-musl*) ;;
    *) echo 'The release tarball requires x86-64 musl GCC.' >&2; exit 1 ;;
esac
commit=$(git rev-parse HEAD)
test -z "$(git status --porcelain --untracked-files=normal)" || {
    echo 'Build the release from a clean Git checkout.' >&2
    exit 1
}
mkdir -p "$out" build
stage="$out/$name"
archive="$stage.tar.gz"
test ! -e "$stage" && test ! -e "$archive" || {
    echo 'Release output already exists. Choose a new output directory.' >&2
    exit 1
}

build=$(mktemp -d "$root/build/linux-package-XXXXXXXX")
cmake -S "$root" -B "$build" -G Ninja -DCMAKE_CXX_COMPILER=g++ -DCMAKE_BUILD_TYPE=Release \
    '-DCMAKE_CXX_FLAGS=-march=x86-64 -mtune=generic' '-DCMAKE_EXE_LINKER_FLAGS=-static' \
    -DNEREUS_RT_BUILD_VALIDATION=OFF -DNEREUS_RT_BUILD_TESTS=OFF -DNEREUS_RT_BUILD_BENCHMARKS=OFF
cmake --build "$build" --parallel "$jobs"

mkdir -p "$stage/bin" "$stage/models" "$stage/visualization"
for binary in supervisor telemetry estimator neural predictor collision rt_cli; do
    install -m 755 "$build/nereus_$binary" "$stage/bin/"
done
cp models/griffith_manifest.json models/griffith_runtime_config.json models/nereus_griffith.nrtw \
    models/open_baseline_manifest.json models/open_runtime_config.json models/nereus_open_baseline.nrtw "$stage/models/"
cp visualization/index.html visualization/app.js visualization/style.css "$stage/visualization/"
cp -R deployment/host/licenses "$stage/"
install -m 755 deployment/host/launch_demo.sh "$stage/"
cp deployment/host/README.md LICENSE DISCLAIMER.md THIRD_PARTY_NOTICES.md KNOWN_LIMITATIONS.md \
    RELEASE_NOTES.md CHANGELOG.md docs/NEREUS_RT_1.1.1_NEURAL_IPC.md docs/HELMFISH_ECO.md "$stage/"

python3 - "$stage" "$version" "$commit" <<'PY'
import hashlib
import json
from pathlib import Path
import subprocess
import sys

stage = Path(sys.argv[1])
version, commit = sys.argv[2:]
files = {p.relative_to(stage).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
         for p in sorted(stage.rglob("*")) if p.is_file()}
manifest = {
    "version": version,
    "status": "release build",
    "commit": commit,
    "dirty": False,
    "platform": "linux-x64",
    "compiler": subprocess.check_output(["g++", "--version"], text=True).splitlines()[0],
    "target": subprocess.check_output(["g++", "-dumpmachine"], text=True).strip(),
    "configuration": "CMake Release, Ninja, static musl, -march=x86-64 -mtune=generic",
    "test_delay_hooks": False,
    "files_sha256": files,
}
(stage / "BUILD-INFO.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
PY

tar -czf "$archive" -C "$out" "$name"
printf '%s\n' "$archive"
