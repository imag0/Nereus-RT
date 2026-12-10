#!/bin/sh
# NEREUS RT — Native QNX 8.0 8-Hour Endurance & Stability Verification Runner
# Usage:
#   ./run_endurance_qnx.sh [stability|stress|scaled_10k] [hours=8] [port=8095]
# Quick smoke check (without modifying defaults):
#   DURATION_S=12 ./run_endurance_qnx.sh stability 0 8095
set -eu

if [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    echo "Usage: $0 [stability|stress|scaled_10k] [hours=8] [port=8095]"
    echo "Env overrides: DURATION_S=<sec> SAMPLE_INTERVAL_S=<sec> INITIAL_TARGETS=<n>"
    exit 0
fi

MODE=${1:-stability}
HOURS=${2:-8}
PORT=${3:-8095}

case "$MODE" in
    stability|stress|scaled_10k) ;;
    *)
        echo "ERROR: Invalid mode '$MODE' (expected stability|stress|scaled_10k)" >&2
        exit 2
        ;;
esac

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
if [ -x "$SCRIPT_DIR/bin/nereus_supervisor" ]; then
    ROOT_DIR="$SCRIPT_DIR"
elif [ -x "$SCRIPT_DIR/../bin/nereus_supervisor" ]; then
    ROOT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
elif [ -x "$SCRIPT_DIR/../build/qnx8-x86_64-release/nereus_supervisor" ]; then
    ROOT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
else
    echo "ERROR: Cannot locate nereus_supervisor relative to $SCRIPT_DIR" >&2
    exit 2
fi

if [ -x "$ROOT_DIR/bin/nereus_supervisor" ]; then
    SUP_BIN="$ROOT_DIR/bin/nereus_supervisor"
else
    SUP_BIN="$ROOT_DIR/build/qnx8-x86_64-release/nereus_supervisor"
fi

if [ -n "${DURATION_S:-}" ]; then
    TOTAL_SEC=$DURATION_S
else
    TOTAL_SEC=$(awk -v h="$HOURS" 'BEGIN { sec = int(h * 3600 + 0.5); if (sec < 10) sec = 10; printf "%d", sec }')
fi

if [ -n "${SAMPLE_INTERVAL_S:-}" ]; then
    POLL_S=$SAMPLE_INTERVAL_S
elif [ "$TOTAL_SEC" -le 60 ]; then
    POLL_S=2
else
    POLL_S=15
fi

if [ "$MODE" = "scaled_10k" ]; then
    INIT_TARGETS=${INITIAL_TARGETS:-10000}
    INIT_SCENARIO="mixed_maritime"
else
    INIT_TARGETS=${INITIAL_TARGETS:-24}
    INIT_SCENARIO="mixed_maritime"
fi

LOG_DIR="$ROOT_DIR/logs"
BENCH_DIR="$ROOT_DIR/benchmarks"
mkdir -p "$LOG_DIR" "$BENCH_DIR"

RUN_NS="qnx_endur_$$"
export NEREUS_RT_NS="$RUN_NS"

SUP_LOG="$LOG_DIR/endurance_qnx_${MODE}_sup.log"
RUN_LOG="$LOG_DIR/endurance_qnx_${MODE}.log"
CSV_FILE="$LOG_DIR/endurance_qnx_${MODE}.csv"
JSON_FILE="$BENCH_DIR/endurance_qnx_${MODE}.json"
STATE_TMP="/tmp/nereus_qnx_endur_state_$$.json"
SUP_PID=""

log_msg() {
    ts=$(date "+%Y-%m-%d %H:%M:%S" 2>/dev/null || echo "now")
    line="$ts $1"
    printf "%s\n" "$line"
    printf "%s\n" "$line" >> "$RUN_LOG"
}

cleanup() {
    trap - EXIT
    set +e
    if [ -n "$SUP_PID" ] && pidin -p "$SUP_PID" family | awk -v pid="$SUP_PID" -v parent="$$" '
        $1 == pid && $5 == parent && $2 ~ /(^|\/)nereus_supervisor$/ { found=1 }
        END { exit !found }'; then
        kill -TERM "$SUP_PID" 2>/dev/null
        attempts=0
        while kill -0 "$SUP_PID" 2>/dev/null && [ "$attempts" -lt 10 ]; do
            sleep 1
            attempts=$((attempts + 1))
        done
        if kill -0 "$SUP_PID" 2>/dev/null; then
            log_msg "[ERROR] Supervisor remained active after its shutdown interval"
            rm -f "$STATE_TMP"
            exit 1
        fi
        wait "$SUP_PID" || { log_msg "[ERROR] Supervisor reported a failed shutdown"; rm -f "$STATE_TMP"; exit 1; }
    fi
    rm -f "$STATE_TMP"
}
trap cleanup EXIT
trap 'exit 1' INT TERM

CONFIRMED_COMMANDS=0
FAILED_COMMANDS=0
post_fault() {
    payload=$1
    if reply=$(curl -fsS --max-time 3 -X POST "http://127.0.0.1:${PORT}/api/fault" \
        -H "Content-Type: application/json" \
        -d "$payload") && printf '%s\n' "$reply" | grep -Eq '"ok"[[:space:]]*:[[:space:]]*true[[:space:]]*[,}]'; then
        CONFIRMED_COMMANDS=$((CONFIRMED_COMMANDS + 1))
    else
        FAILED_COMMANDS=$((FAILED_COMMANDS + 1))
        log_msg "[ERROR] Fault command transport or acknowledgement failed for $payload"
    fi
}

: > "$RUN_LOG"
printf "elapsed_s,sim_time_s,proc_count,restarts,cycles,misses,p50_us,p99_us,ood_gate,sim_vessels,tracked_vessels,mmg_active,mem_mb,free_kb,reset_epoch,tick_seq,prediction_seq\n" > "$CSV_FILE"

log_msg "[INFO] NEREUS RT QNX Endurance Runner starting: mode=$MODE total_sec=$TOTAL_SEC port=$PORT ns=$RUN_NS sup=$SUP_BIN"

"$SUP_BIN" \
    --asset-root "$ROOT_DIR" \
    --viz-dir "$ROOT_DIR/visualization" \
    --scenario "$INIT_SCENARIO" \
    --targets "$INIT_TARGETS" \
    --http-port "$PORT" \
    --duration $((TOTAL_SEC + 15)) \
    </dev/null >"$SUP_LOG" 2>&1 &
SUP_PID=$!

BASE_URL="http://127.0.0.1:${PORT}"
READY=0
WAIT_I=0
while [ "$WAIT_I" -lt 40 ]; do
    if curl -fsS --max-time 2 "${BASE_URL}/api/state" > "$STATE_TMP" 2>/dev/null; then
        if grep -q '"ownship"' "$STATE_TMP" && grep -Eq "\"supervisor_pid\"[[:space:]]*:[[:space:]]*$SUP_PID([[:space:]]*[,}])" "$STATE_TMP"; then
            READY=1
            break
        fi
    fi
    sleep 1
    WAIT_I=$((WAIT_I + 1))
done

if [ "$READY" -ne 1 ]; then
    log_msg "[ERROR] Supervisor failed to become ready on ${BASE_URL} within 40s"
    exit 1
fi

log_msg "[INFO] QNX Supervisor ready (PID=$SUP_PID). Beginning ${TOTAL_SEC}s endurance monitoring..."

START_EPOCH=$(date +%s)
ELAPSED=0
LAST_PHASE=-1
SAMPLES=0
MISSED_POLLS=0
NAN_OR_INF=0
STALL_COUNT=0
LAST_SIM_T="-1"
LAST_SIM_EPOCH="-1"
LAST_TICK="-1"
LAST_PREDICTION="-1"
MAX_P99_US="0.0"
MIN_MEM_MB=""
START_MEM_MB=""
END_MEM_MB="0.0"
MAX_MEM_MB="0.0"
LAST_MISSES=0
LAST_CYCLES=0
LAST_RESTARTS=0
PROC_COUNT_OK=1
INJECTED_FAULTS=0

while [ "$ELAPSED" -lt "$TOTAL_SEC" ]; do
    if ! kill -0 "$SUP_PID" 2>/dev/null; then
        log_msg "[ERROR] Supervisor PID=$SUP_PID exited unexpectedly at T+${ELAPSED}s"
        exit 1
    fi

    # Phase scheduler
    if [ "$MODE" = "stability" ]; then
        STEP_LEN=$((TOTAL_SEC / 6))
        [ "$STEP_LEN" -lt 6 ] && STEP_LEN=6
        PHASE=$((ELAPSED / STEP_LEN))
        if [ "$PHASE" -ne "$LAST_PHASE" ]; then
            LAST_PHASE=$PHASE
            case $((PHASE % 6)) in
                0) SC="mixed_maritime" ;;
                1) SC="shipping_corridors" ;;
                2) SC="fishing_grounds" ;;
                3) SC="port_approach" ;;
                4) SC="crossing_lanes" ;;
                5) SC="tss_corridor" ;;
            esac
            post_fault "{\"action\":\"set_scenario\",\"scenario\":\"${SC}\"}"
            log_msg "[STABILITY] T+${ELAPSED}s switched scenario -> ${SC}"
        fi
    elif [ "$MODE" = "scaled_10k" ]; then
        STEP_LEN=$((TOTAL_SEC / 4))
        [ "$STEP_LEN" -lt 6 ] && STEP_LEN=6
        PHASE=$((ELAPSED / STEP_LEN))
        if [ "$PHASE" -ne "$LAST_PHASE" ]; then
            LAST_PHASE=$PHASE
            case $((PHASE % 4)) in
                0) SC="mixed_maritime" ;;
                1) SC="shipping_corridors" ;;
                2) SC="fishing_grounds" ;;
                3) SC="crossing_lanes" ;;
            esac
            post_fault "{\"action\":\"set_scenario\",\"scenario\":\"${SC}\"}"
            post_fault "{\"action\":\"target_count\",\"count\":10000}"
            log_msg "[SCALED_10K] T+${ELAPSED}s switched scenario -> ${SC} (target_count=10000)"
        fi
    else
        STEP_LEN=$((TOTAL_SEC / 8))
        [ "$STEP_LEN" -lt 4 ] && STEP_LEN=4
        PHASE=$((ELAPSED / STEP_LEN))
        if [ "$PHASE" -ne "$LAST_PHASE" ]; then
            LAST_PHASE=$PHASE
            case $((PHASE % 8)) in
                0) post_fault "{\"action\":\"reset_all\"}"; post_fault "{\"action\":\"target_count\",\"count\":24}" ;;
                1) post_fault "{\"action\":\"gnss_denied\",\"enabled\":true}"; INJECTED_FAULTS=$((INJECTED_FAULTS + 1)) ;;
                2) post_fault "{\"action\":\"gnss_denied\",\"enabled\":false}"; post_fault "{\"action\":\"gnss_corrupted\",\"enabled\":true}"; INJECTED_FAULTS=$((INJECTED_FAULTS + 1)) ;;
                3) post_fault "{\"action\":\"gnss_corrupted\",\"enabled\":false}"; post_fault "{\"action\":\"target_count\",\"count\":10000}" ;;
                4) post_fault "{\"action\":\"kill_neural\",\"enabled\":true}"; INJECTED_FAULTS=$((INJECTED_FAULTS + 1)) ;;
                5) post_fault "{\"action\":\"radar_denied\",\"enabled\":true}"; INJECTED_FAULTS=$((INJECTED_FAULTS + 1)) ;;
                6) post_fault "{\"action\":\"radar_denied\",\"enabled\":false}"; post_fault "{\"action\":\"set_scenario\",\"scenario\":\"crossing_lanes\"}" ;;
                7) post_fault "{\"action\":\"reset_all\"}"; post_fault "{\"action\":\"target_count\",\"count\":24}" ;;
            esac
            log_msg "[STRESS] T+${ELAPSED}s entered fault/load stage $((PHASE % 8))"
        fi
    fi

    if curl -fsS --max-time 3 "${BASE_URL}/api/state" > "$STATE_TMP" 2>/dev/null &&
       grep -Eq "\"supervisor_pid\"[[:space:]]*:[[:space:]]*$SUP_PID([[:space:]]*[,}])" "$STATE_TMP"; then
        if grep -qiE ':[ ]*(nan|-?inf(inity)?)([,}]|$)' "$STATE_TMP"; then
            NAN_OR_INF=$((NAN_OR_INF + 1))
            log_msg "[WARN] Non-finite JSON value observed at T+${ELAPSED}s"
        fi

        # Extract scalar summary + process PIDs in single awk pass
        PARSED=$(awk '
        BEGIN {
            RS=","; FS=":";
            sim_t=""; epoch=""; tick=""; prediction="";
            misses="0"; cycles="0"; p50="0"; p99="0";
            ood="0"; sim_v="0"; trk_v="0"; mmg_v="0"; restarts=0; pids="";
        }
        function advance(token,    i, c) {
            for (i=1; i<=length(token); i++) {
                c=substr(token,i,1);
                if (escaped) { escaped=0; continue; }
                if (quoted && c=="\\") { escaped=1; continue; }
                if (c=="\"") { quoted=!quoted; continue; }
                if (!quoted && (c=="{" || c=="[")) depth++;
                if (!quoted && (c=="}" || c=="]")) depth--;
            }
        }
        {
            key=$1;
            if (!quoted && depth == 0) sub(/^[[:space:]]*\{/, "", key);
            if (!quoted && depth <= 1) {
                value=$2;
                sub(/^[[:space:]]*/, "", value);
                sub(/[[:space:]}]*$/, "", value);
                if (key ~ /^[[:space:]]*"sim_time_s"[[:space:]]*$/) sim_t=value;
                if (key ~ /^[[:space:]]*"reset_epoch"[[:space:]]*$/) epoch=value;
                if (key ~ /^[[:space:]]*"tick_seq"[[:space:]]*$/) tick=value;
                if (key ~ /^[[:space:]]*"prediction_seq"[[:space:]]*$/) prediction=value;
            }
            advance($0);
            gsub(/[{}[\]]/, "", $0);
            if ($0 ~ /"deadline_misses":/ && misses == "0") {
                split($0, a, "\"deadline_misses\":"); if (a[2] ~ /^[0-9]+$/) misses = a[2];
            }
            if ($0 ~ /"cycle_count":/ && cycles == "0") {
                split($0, a, "\"cycle_count\":"); if (a[2] ~ /^[0-9]+$/) cycles = a[2];
            }
            if ($0 ~ /"median_us":/ && p50 == "0") {
                split($0, a, "\"median_us\":"); p50 = a[2];
            }
            if ($0 ~ /"p99_us":/ && p99 == "0") {
                split($0, a, "\"p99_us\":"); p99 = a[2];
            }
            if ($0 ~ /"ood_gate":/) {
                split($0, a, "\"ood_gate\":"); ood = a[2];
            }
            if ($0 ~ /"simulated_vessel_count":/) {
                split($0, a, "\"simulated_vessel_count\":"); sim_v = a[2];
            }
            if ($0 ~ /"tracked_vessel_count":/) {
                split($0, a, "\"tracked_vessel_count\":"); trk_v = a[2];
            }
            if ($0 ~ /"mmg_active_count":/) {
                split($0, a, "\"mmg_active_count\":"); mmg_v = a[2];
            }
            if ($0 ~ /"restarts":/) {
                split($0, a, "\"restarts\":"); restarts += int(a[2]);
            }
            if ($0 ~ /"pid":/) {
                split($0, a, "\"pid\":");
                v = int(a[2]);
                if (v > 0) pids = (pids == "" ? v : pids "," v);
            }
        }
        END {
            if (sim_t !~ /^[0-9]+([.][0-9]+)?([eE][-+]?[0-9]+)?$/ || epoch !~ /^[0-9]+$/ ||
                tick !~ /^[0-9]+$/ || prediction !~ /^[0-9]+$/) exit 2;
            printf "%s|%s|%s|%s|%s|%s|%s|%s|%s|%d|%s|%s|%s|%s\n",
                sim_t, misses, cycles, p50, p99, ood, sim_v, trk_v, mmg_v, restarts, pids, epoch, tick, prediction;
        }' "$STATE_TMP") || PARSED=""
        if [ -z "$PARSED" ]; then
            MISSED_POLLS=$((MISSED_POLLS + 1))
            log_msg "[WARN] Missing simulator progress fields at T+${ELAPSED}s"
        else

            IFS='|' read -r SIM_T MISSES CYCLES P50_US P99_US OOD SIM_V TRK_V MMG_V RESTARTS PROC_PIDS SIM_EPOCH SIM_TICK PREDICTION_SEQ <<EOF
$PARSED
EOF
            ALL_PIDS="$SUP_PID,$PROC_PIDS"

            MEM_INFO=$(pidin -F "%a %N %d" 2>/dev/null | awk -v plist=",$ALL_PIDS," '
            function to_kb(s,    n) {
                n = s;
                if (s ~ /[Gg]$/) { sub(/[Gg]$/, "", n); return n * 1048576.0; }
                if (s ~ /[Mm]$/) { sub(/[Mm]$/, "", n); return n * 1024.0; }
                if (s ~ /[Kk]$/) { sub(/[Kk]$/, "", n); return n + 0.0; }
                return n / 1024.0;
            }
            {
                pid = $1;
                if (index(plist, "," pid ",") > 0 && $2 ~ /^nereus_/) {
                    if (!(pid in seen)) {
                        seen[pid] = 1;
                        cnt++;
                        total_kb += to_kb($3);
                    }
                }
            }
            END {
                printf "%d|%.2f", cnt, total_kb / 1024.0;
            }')
            IFS='|' read -r PROC_CNT MEM_MB <<EOF
$MEM_INFO
EOF
            FREE_KB=$(df -k "$ROOT_DIR" 2>/dev/null | awk 'NR==2{print $4}')
            [ -z "$FREE_KB" ] && FREE_KB=0

            SAMPLES=$((SAMPLES + 1))
            LAST_MISSES=$MISSES
            LAST_CYCLES=$CYCLES
            LAST_RESTARTS=$RESTARTS
            [ "$PROC_CNT" -lt 6 ] && PROC_COUNT_OK=0

            if [ -z "$START_MEM_MB" ]; then
                START_MEM_MB=$MEM_MB
                MIN_MEM_MB=$MEM_MB
            fi
            END_MEM_MB=$MEM_MB
            MAX_MEM_MB=$(awk -v a="$MAX_MEM_MB" -v b="$MEM_MB" 'BEGIN { printf "%.2f", (b>a?b:a) }')
            MAX_P99_US=$(awk -v a="$MAX_P99_US" -v b="$P99_US" 'BEGIN { printf "%.2f", (b>a?b:a) }')

            STALLED=$(awk -v cur="$SIM_T" -v prev="$LAST_SIM_T" -v epoch="$SIM_EPOCH" -v last="$LAST_SIM_EPOCH" \
                -v tick="$SIM_TICK" -v old_tick="$LAST_TICK" -v seq="$PREDICTION_SEQ" -v old_seq="$LAST_PREDICTION" '
                BEGIN { print (epoch < last || (epoch == last && (cur <= prev || tick <= old_tick || seq <= old_seq))) ? 1 : 0 }')
            if [ "$STALLED" -eq 1 ]; then
                STALL_COUNT=$((STALL_COUNT + 1))
            fi
            LAST_SIM_T=$SIM_T
            LAST_SIM_EPOCH=$SIM_EPOCH
            LAST_TICK=$SIM_TICK
            LAST_PREDICTION=$PREDICTION_SEQ

            printf "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n" \
                "$ELAPSED" "$SIM_T" "$PROC_CNT" "$RESTARTS" "$CYCLES" "$MISSES" \
                "$P50_US" "$P99_US" "$OOD" "$SIM_V" "$TRK_V" "$MMG_V" "$MEM_MB" "$FREE_KB" \
                "$SIM_EPOCH" "$SIM_TICK" "$PREDICTION_SEQ" >> "$CSV_FILE"

            if [ $((SAMPLES % 12)) -eq 1 ]; then
                log_msg "[SAMPLE] T+${ELAPSED}s sim=${SIM_T}s procs=${PROC_CNT}/6 cycles=${CYCLES} misses=${MISSES} p99=${P99_US}us ood=${OOD} simV=${SIM_V} trkV=${TRK_V} mmg=${MMG_V} mem=${MEM_MB}MB"
            fi
        fi
    else
        MISSED_POLLS=$((MISSED_POLLS + 1))
        log_msg "[WARN] HTTP poll timeout/failure at T+${ELAPSED}s"
    fi

    sleep "$POLL_S"
    NOW_EPOCH=$(date +%s)
    ELAPSED=$((NOW_EPOCH - START_EPOCH))
done

MEM_GROWTH_MB=$(awk -v a="${START_MEM_MB:-0}" -v b="${END_MEM_MB:-0}" 'BEGIN { printf "%.2f", b - a }')

VERDICT="PASS"
if [ "$SAMPLES" -eq 0 ] || [ "$NAN_OR_INF" -gt 0 ] || [ "$PROC_COUNT_OK" -eq 0 ]; then
    VERDICT="FAIL"
fi
if [ "$MODE" != "stress" ] && { [ "$LAST_MISSES" -gt 0 ] || [ "$LAST_RESTARTS" -gt 0 ]; }; then
    VERDICT="FAIL"
fi
EVIDENCE_STATUS="COMPLETE"
if [ "$FAILED_COMMANDS" -gt 0 ] || [ "$MISSED_POLLS" -gt 0 ] || [ "$STALL_COUNT" -gt 0 ]; then
    EVIDENCE_STATUS="INCOMPLETE"
fi

cat > "$JSON_FILE" <<EOF
{
  "platform": "qnx_nto_8.0_x86_64",
  "mode": "$MODE",
  "target_duration_s": $TOTAL_SEC,
  "actual_elapsed_s": $ELAPSED,
  "samples": $SAMPLES,
  "missed_polls": $MISSED_POLLS,
  "nan_or_inf": $NAN_OR_INF,
  "sim_stall_samples": $STALL_COUNT,
  "predictor_cycles": $LAST_CYCLES,
  "deadline_misses": $LAST_MISSES,
  "max_p99_us": $MAX_P99_US,
  "process_restarts": $LAST_RESTARTS,
  "scheduled_fault_windows": $INJECTED_FAULTS,
  "acknowledged_commands": $CONFIRMED_COMMANDS,
  "failed_commands": $FAILED_COMMANDS,
  "start_data_mem_mb": ${START_MEM_MB:-0.0},
  "end_data_mem_mb": ${END_MEM_MB:-0.0},
  "max_data_mem_mb": $MAX_MEM_MB,
  "data_mem_growth_mb": $MEM_GROWTH_MB,
  "verdict": "$VERDICT",
  "evidence_status": "$EVIDENCE_STATUS"
}
EOF

log_msg "[SUMMARY] verdict=$VERDICT samples=$SAMPLES cycles=$LAST_CYCLES misses=$LAST_MISSES restarts=$LAST_RESTARTS max_p99_us=$MAX_P99_US mem_start=${START_MEM_MB:-0}MB mem_end=${END_MEM_MB:-0}MB growth=${MEM_GROWTH_MB}MB"
[ "$VERDICT" = "PASS" ] && [ "$EVIDENCE_STATUS" = "COMPLETE" ]
