#!/bin/sh
# Run from the staged public asset directory on a QNX target.
set -eu
mode=$1
case "$mode" in
    regression)
        out=$2
        mkdir -p "$out"
        failed=0
        run() {
            name=$1
            shift
            if "$@" >"$out/$name.txt" 2>&1; then code=0; else code=$?; failed=1; fi
            printf '%s,%s\n' "$name" "$code" | tee -a "$out/status.csv"
        }
        : >"$out/status.csv"
        uname -srm >"$out/environment.txt"
        run unit bin/nereus_rt_unit_tests
        if [ -x bin/nereus_rt_helmfish_eco_tests ]; then
            run helmfish_eco bin/nereus_rt_helmfish_eco_tests
        fi
        run navigation bin/nereus_rt_colreg_tests
        run navigation_deterministic bin/nereus_rt_colreg_tests --phase6-deterministic
        run open_parity bin/nereus_rt_parity_tests . --open
        run griffith_parity bin/nereus_rt_parity_tests . --griffith
        run integration bin/nereus_rt_integration_tests ./bin
        run fault bin/nereus_rt_fault_tests ./bin
        run ipc_timeout bin/nereus_validation_ipc
        if [ -x bin/nereus_validation_qnx_lifecycle ]; then
            run lifecycle bin/nereus_validation_qnx_lifecycle 100
        fi
        run sensor bin/nereus_validation_sensor
        run replay bin/nereus_validation_replay 20261210 10000 4
        exit "$failed"
        ;;
    resources)
        supervisor=$2
        interval=${3:-120}
        case "$supervisor:$interval" in *[!0-9:]*|0:*|*:0|:*|*:) exit 2 ;; esac
        while kill -0 "$supervisor" 2>/dev/null; do
            date -u '+%Y-%m-%dT%H:%M:%SZ'
            workers=$(pidin family | awk -v parent="$supervisor" '
                $5 == parent && $2 ~ /\/nereus_(telemetry|estimator|neural|predictor|collision)$/ { print $1 }
            ')
            for pid in "$supervisor" $workers; do
                pidin -p "$pid" times || true
                pidin -p "$pid" mem || true
                pidin -p "$pid" fd || true
            done
            sleep "$interval"
        done
        ;;
    *) exit 2 ;;
esac
