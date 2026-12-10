#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
if [ -z "${NEREUS_RT_NS:-}" ]; then
    export NEREUS_RT_NS="release_$$"
fi

exec "$root/bin/nereus_supervisor" \
    --asset-root "$root" --viz-dir "$root/visualization" \
    --http-port 8090 --targets 6 --scenario port_approach "$@"
