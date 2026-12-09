#!/bin/sh
set -eu

if [ -z "${QNX_HOST:-}" ] || [ -z "${QNX_TARGET:-}" ]; then
    echo "ERROR: QNX_HOST and QNX_TARGET must be set. Source QNX SDP 8.0 qnxsdp-env.sh first." >&2
    exit 1
fi

ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
cd "$ROOT_DIR"

cmake --preset qnx8-x86_64-release
cmake --build --preset qnx8-x86_64-release -j 8

export NEREUS_BUILD_DIR="$ROOT_DIR/build/qnx8-x86_64-release"
export NEREUS_SRC_DIR="$ROOT_DIR"
mkdir -p "$ROOT_DIR/artifacts" "$NEREUS_BUILD_DIR"

# Run mkifs from build dir so procnto-smp-instr.sym stays out of repo root
cd "$NEREUS_BUILD_DIR"
mkifs -v -r "$QNX_TARGET/x86_64" \
    "$ROOT_DIR/deployment/qnx/nereus_rt.build" \
    "$ROOT_DIR/artifacts/nereus_rt_x86_64.ifs"
cd "$ROOT_DIR"

echo "Built QNX 8.0 bootable image: $ROOT_DIR/artifacts/nereus_rt_x86_64.ifs"
echo "Run in QEMU:"
echo "  qemu-system-x86_64 -m 1024 -smp 4 -nographic -serial mon:stdio -kernel artifacts/nereus_rt_x86_64.ifs -nic user,model=e1000,hostfwd=tcp::8090-:8090"
