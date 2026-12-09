#!/bin/sh
set -eu

ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
SUP="$ROOT_DIR/build/linux-release/nereus_supervisor"
if [ ! -x "$SUP" ]; then
    echo "Linux binaries not built yet. Building via tools/build_linux.sh..."
    sh "$ROOT_DIR/tools/build_linux.sh"
fi

echo "Starting NEREUS RT 6-process POSIX runtime on http://127.0.0.1:8090 ..."
exec "$SUP" --asset-root "$ROOT_DIR" --viz-dir "$ROOT_DIR/visualization" --http-port 8090 --targets 6 --scenario port_approach
