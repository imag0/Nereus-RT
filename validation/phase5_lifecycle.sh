#!/bin/sh
# Run inside a dedicated QNX guest at the staged asset root.
set -eu
count=${1:-100}
case "$count" in *[!0-9]*|0|'') exit 2 ;; esac
out=$2
mkdir -p "$out"
namespace=p5_boot_$$
export NEREUS_RT_NS=$namespace

printf 'cycle,workers,exit,clean\n' > "$out/full-process-lifecycle.csv"
cycle=1
while [ "$cycle" -le "$count" ]; do
    bin/nereus_supervisor --no-http --targets 6 --duration 1 > "$out/supervisor-$cycle.txt" 2>&1 &
    pid=$!
    sleep 0.25
    children=$(pidin family | awk -v parent="$pid" '$5 == parent && $2 ~ /nereus_/ { print $1 }')
    workers=$(printf '%s\n' "$children" | awk 'NF { n++ } END { print n+0 }')
    code=0
    wait "$pid" || code=$?
    clean=1
    for child in $children; do
        if kill -0 "$child" 2>/dev/null; then clean=0; fi
    done
    if kill -0 "$pid" 2>/dev/null || test -e "/dev/nereus_rt_$namespace" ||
       test -e "/dev/shmem/nereus_rt_${namespace}_state" ||
       test -e "/dev/name/local/${namespace}_est_svc"; then clean=0; fi
    printf '%s,%s,%s,%s\n' "$cycle" "$workers" "$code" "$clean" >> "$out/full-process-lifecycle.csv"
    if [ "$workers" -ne 5 ] || [ "$code" -ne 0 ] || [ "$clean" -ne 1 ]; then
        printf 'Lifecycle failure in cycle %s\n' "$cycle" >&2
        exit 1
    fi
    cycle=$((cycle + 1))
done
