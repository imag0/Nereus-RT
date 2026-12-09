#!/bin/sh
set -eu
MODE=${1:-stability}
HOURS=${2:-10}
PORT=${3:-8096}
ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
echo "Launching NEREUS RT ${HOURS}h ${MODE} endurance run..."
exec python3 "$ROOT_DIR/tools/endurance_runner.py" --mode "$MODE" --hours "$HOURS" --port "$PORT"
