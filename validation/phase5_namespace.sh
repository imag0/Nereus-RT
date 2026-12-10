#!/bin/sh
# Run inside a dedicated QNX guest at the staged asset root.
set -eu
out=$1
mkdir -p "$out"
first=p5_dual_a_$$
second=p5_dual_b_$$
device_a=/dev/nereus_rt_$first
device_b=/dev/nereus_rt_$second
shm_a=/dev/shmem/nereus_rt_${first}_state
shm_b=/dev/shmem/nereus_rt_${second}_state
test ! -e /dev/nereus_rt

NEREUS_RT_NS=$first bin/nereus_supervisor --no-http --targets 6 --duration 15 > "$out/first.txt" 2>&1 &
pid_a=$!
NEREUS_RT_NS=$second bin/nereus_supervisor --no-http --targets 12 --duration 15 > "$out/second.txt" 2>&1 &
pid_b=$!
sleep 4
cat "$device_a" > "$out/first.json"
cat "$device_b" > "$out/second.json"
grep -q '"snapshot_status":"fresh".*"target_count":6,' "$out/first.json"
grep -q '"snapshot_status":"fresh".*"target_count":12,' "$out/second.json"
ls -l "$device_a" "$device_b" "$shm_a" "$shm_b" > "$out/registrations.txt"
awk -v a="$shm_a" -v b="$shm_b" '
    $NF == a && substr($1, 2) == "rw-------" { first=1 }
    $NF == b && substr($1, 2) == "rw-------" { second=1 }
    END { exit !(first && second) }' "$out/registrations.txt"

workers=$(pidin family | awk -v parent="$pid_a" '$5 == parent && $2 ~ /nereus_/ { print $1 }')
test "$(printf '%s\n' "$workers" | awk 'NF { n++ } END { print n+0 }')" -eq 5
for pid in "$pid_a" $workers; do
    pidin -p "$pid" abilities > "$out/abilities-$pid.txt"
    grep -Eq 'mem_phys[[:space:]]+--LI([[:space:]]|$)' "$out/abilities-$pid.txt"
done

kill -TERM "$pid_a"
wait "$pid_a"
test ! -e "$device_a"
test ! -e "$shm_a"
sleep 1
cat "$device_b" > "$out/second-after.json"
grep -q '"snapshot_status":"fresh".*"target_count":12,' "$out/second-after.json"
tick() { sed -n 's/.*"tick_seq":\([0-9][0-9]*\),.*/\1/p' "$1"; }
test "$(tick "$out/second-after.json")" -gt "$(tick "$out/second.json")"
kill -TERM "$pid_b"
wait "$pid_b"
test ! -e "$device_b"
test ! -e "$shm_b"
test ! -e /dev/nereus_rt
printf 'namespace_isolation=pass mem_phys_denied_and_inherited=6/6\n'
