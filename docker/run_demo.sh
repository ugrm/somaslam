#!/bin/bash
# Headless SoMaSLAM demo.
#  1. runs log_runner on a CARMEN log with the dataset's slam$POSTFIX.yaml (soft Manhattan
#     landmark-landmark constraints on),
#  2. optionally (BASELINE=1, default) runs it again with landmark-landmark constraints
#     disabled (landmark_min_length_threshold raised so no pair qualifies),
#  3. evaluates both trajectories against the Freiburg ground-truth relations with
#     metricEvaluator (as datasets/eval.sh does) and prints "[demo] RESULT: PASS|FAIL".
# Environment: DATASET (mit-killian), POSTFIX ("" = slam.yaml; e.g. -4, -11), BASELINE (1), SOMASLAM_DATA_ROOT
# (/opt/somaslam_data), SOMASLAM_OUTPUT_DIR (default: a new mktemp -d directory),
# SOMASLAM_TIMEOUT (seconds per run, 1800).
set -u
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /opt/somaslam_ws/devel/setup.bash

DATASET="${DATASET:-mit-killian}"
POSTFIX="${POSTFIX-}"
BASELINE="${BASELINE:-1}"
DATA_ROOT="${SOMASLAM_DATA_ROOT:-/opt/somaslam_data}"
OUT="${SOMASLAM_OUTPUT_DIR:-$(mktemp -d)}"
TIMEOUT="${SOMASLAM_TIMEOUT:-1800}"
EVAL=/opt/metricEvaluator/metricEvaluator
PKG="$(rospack find sparse_gslam)"
CONFIG="$PKG/datasets/$DATASET/slam$POSTFIX.yaml"
SRC="$DATA_ROOT/$DATASET"
REL="$SRC/$DATASET.relations"
CHI2_LINK=/root/sparse-gslam/src/sparse_gslam/datasets

fail() { echo "[demo] $*"; echo "[demo] RESULT: FAIL"; exit 1; }

[ -f "$SRC/$DATASET.log" ] || fail "missing $SRC/$DATASET.log"
[ -f "$CONFIG" ] || fail "missing config $CONFIG"
echo "[demo] dataset=$DATASET config=slam$POSTFIX.yaml output=$OUT"

# run_one <label> <slam config>; sets RUN_OK, RUN_TRANS, RUN_ROT
run_one() {
    local label="$1" config="$2" dir="$OUT/$1" start status elapsed pid
    mkdir -p "$dir"
    ln -sf "$SRC/$DATASET.log" "$dir/$DATASET.log"
    # drone.cpp writes *_ll_constraint_errors.txt to this hard-coded path
    ln -sfn "$dir" "$CHI2_LINK"
    local runlog="$dir/log_runner.txt"
    RUN_OK=0; RUN_TRANS="-"; RUN_ROT="-"
    echo "[demo] === $label: running log_runner ==="
    start=$(date +%s)
    roslaunch /opt/somaslam_ws/docker/log_runner_headless.launch dataset:="$DATASET" \
        postfix:="$POSTFIX" dataset_dir:="$dir/" slam_config:="$config" > "$runlog" 2>&1 &
    pid=$!
    status="timeout"
    while [ $(( $(date +%s) - start )) -lt "$TIMEOUT" ]; do
        if grep -q "Log runner finished" "$runlog"; then status="done"; break; fi
        if ! kill -0 "$pid" 2>/dev/null; then status=died; break; fi
        sleep 2
    done
    elapsed=$(( $(date +%s) - start ))
    kill -INT "$pid" 2>/dev/null; wait "$pid" 2>/dev/null
    echo "[demo] $label: log_runner $status after ${elapsed}s"
    grep -E "^(Number of poses|Number of landmarks|Total constraints added|Unique constraint pairs|Total number of removed)" \
        "$runlog" | tail -n 5 | sed 's/^/[demo]   /'
    grep -q "Error opening file" "$runlog" && echo "[demo]   WARNING: drone.cpp could not open its chi-squared log"
    local result="$dir/$DATASET.result"
    if [ "$status" != "done" ] || [ ! -s "$result" ]; then
        tail -n 20 "$runlog"; return
    fi
    echo "[demo] $label: $(wc -l < "$result") trajectory poses in $result"
    awk '{s+=$1; if ($1>m) m=$1; c++} END {if (c) printf "[demo]   front end: %d frames, mean %.2f ms, max %.2f ms\n", c, 1000*s/c, 1000*m}' "$dir/$DATASET.ftime"
    awk '{s+=$1; if ($1>m) m=$1; c++} END {if (c) printf "[demo]   back end:  %d calls, mean %.2f ms, max %.2f ms\n", c, 1000*s/c, 1000*m}' "$dir/$DATASET.btime"
    RUN_OK=1
    [ -f "$REL" ] || return
    (cd "$dir" && "$EVAL" -s "$result" -r "$REL" -w "{1.0,1.0,1.0,0.0,0.0,0.0}" \
        -e "$dir/trans_error.log" -o "$dir/$DATASET.log" > "$dir/eval_trans.txt" 2>&1)
    (cd "$dir" && "$EVAL" -s "$result" -r "$REL" -w "{0.0,0.0,0.0,1.0,1.0,1.0}" \
        -e "$dir/rot_error.log" -o "$dir/$DATASET.log" > "$dir/eval_rot.txt" 2>&1)
    RUN_TRANS=$(awk -F', ' 'NR==2 {printf "%.3f +- %.3f m (max %.2f, n=%d)", $1, $2, $4, $5}' "$dir/trans_error.log" 2>/dev/null)
    RUN_ROT=$(awk -F', ' 'NR==2 {printf "%.2f +- %.2f deg (max %.2f, n=%d)", $1, $2, $4, $5}' "$dir/rot_error.log" 2>/dev/null)
    echo "[demo]   absolute translational error: ${RUN_TRANS:--}"
    echo "[demo]   absolute rotational error:    ${RUN_ROT:--}"
}

run_one somaslam "$CONFIG"
SOMA_OK=$RUN_OK; SOMA_TRANS=$RUN_TRANS; SOMA_ROT=$RUN_ROT

if [ "$BASELINE" = 1 ]; then
    base_cfg="$OUT/slam$POSTFIX-no-ll.yaml"
    sed 's/^landmark_min_length_threshold:.*/landmark_min_length_threshold: 1000000000.0/' "$CONFIG" > "$base_cfg"
    run_one no_ll_constraints "$base_cfg"
    echo "[demo] summary ($DATASET, slam$POSTFIX):"
    echo "[demo]   SoMaSLAM          trans ${SOMA_TRANS:--} | rot ${SOMA_ROT:--}"
    echo "[demo]   without LL edges  trans ${RUN_TRANS:--} | rot ${RUN_ROT:--}"
fi

[ "$SOMA_OK" = 1 ] || fail "SoMaSLAM run did not complete"
if [ -f "$REL" ] && [ -z "$SOMA_TRANS" ]; then
    fail "metric evaluation failed (see $OUT/somaslam/eval_trans.txt)"
fi
echo "[demo] RESULT: PASS"
