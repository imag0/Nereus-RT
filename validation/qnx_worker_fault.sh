#!/bin/sh
# Bounded pause or exit of a worker owned by the supplied validation supervisor.
set -eu
supervisor=$1
worker_pid=$2
worker=$3
action=$4

case "$supervisor:$worker_pid" in
    *[!0-9:]*|0:*|*:0|:*|*:) exit 2 ;;
esac
case "$worker" in
    telemetry|estimator|neural|predictor|collision) ;;
    *) exit 2 ;;
esac

pidin -p "$worker_pid" family | awk -v pid="$worker_pid" -v parent="$supervisor" -v name="nereus_$worker" '
    $1 == pid && $2 ~ ("/" name "$") && $5 == parent { found=1 }
    END { exit !found }
'
case "$action" in
    pause)
        trap 'kill -CONT "$worker_pid" 2>/dev/null || true' EXIT HUP INT TERM
        kill -STOP "$worker_pid"
        echo "paused $worker $worker_pid"
        sleep 4 ;;
    exit)
        kill -KILL "$worker_pid"
        echo "exited $worker $worker_pid" ;;
    *) exit 2 ;;
esac
