#!/usr/bin/env bash
# Headless end-to-end simulation verification with ground-truth tape-touch & collision audit.
set -eo pipefail
cd "$(dirname "$0")"

TASK="${1:-task1}"
VISION="${2:-esp32}"
DOMAIN="${3:-175}"
case "$TASK" in task1|task2) ;; *) echo "Usage: bash verify_simulation.sh [task1|task2] [esp32|legacy] [domain_id]" >&2; exit 2;; esac
case "$VISION" in esp32|legacy) ;; *) echo "Usage: bash verify_simulation.sh [task1|task2] [esp32|legacy] [domain_id]" >&2; exit 2;; esac

MODE="${4:-clean}"
case "$MODE" in clean) NOISE=false ;; noisy) NOISE=true ;; *) exit 2 ;; esac
OUT_DIR="${VERIFY_DIR:-$PWD/log/verify_${TASK}_${VISION}_${MODE}}"
BAG_ARGS=()
if [[ -n "${5:-}" ]]; then
    [[ ! -e "$5" ]] || { echo "Bag path already exists"; exit 2; }
    BAG_ARGS=("$5")
fi
mkdir -p "$OUT_DIR/bin" "$OUT_DIR/roslog"

source /opt/ros/jazzy/setup.bash
source "$PWD/install/local_setup.bash"

export ROS_LOG_DIR="$OUT_DIR/roslog"
export ROS_DOMAIN_ID="$DOMAIN"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION="amr_eval_${TASK}_$$"
export QT_QPA_PLATFORM=offscreen
export GZ_SIM_RESOURCE_PATH="$PWD/install/amr_description/share${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

REAL_GZ="$(which gz)"
printf '#!/bin/bash\nexec "%s" sim -s --headless-rendering "${@:2}"\n' "$REAL_GZ" > "$OUT_DIR/bin/gz"
chmod +x "$OUT_DIR/bin/gz"
export PATH="$OUT_DIR/bin:$PATH"

# The evaluator subscribes to Gazebo directly to retain model names and timestamps.
: > "$OUT_DIR/report.json"
python3 -u "$PWD/tools/evaluate_sim.py" "$TASK" "$OUT_DIR/report.json" "${BAG_ARGS[@]}" > "$OUT_DIR/eval.log" 2>&1 &
EVAL_PID=$!

setsid env --default-signal=INT ros2 launch amr_description autonomous.launch.py task:="$TASK" vision:="$VISION" viewer:=none noise:="$NOISE" > "$OUT_DIR/launch.log" 2>&1 &
SIM_PID=$!

COMPLETED=0
for i in $(seq 1 180); do
    if grep -qE 'TASK [12] COMPLETED' "$OUT_DIR/launch.log" 2>/dev/null; then
        COMPLETED=1
        echo "Completed at wall t=${i}s"
        break
    fi
    if ! kill -0 "$EVAL_PID" 2>/dev/null; then echo "Evaluator stopped"; break; fi
    if ! kill -0 "$SIM_PID" 2>/dev/null; then
        echo "Launch exited early at t=${i}s"
        break
    fi
    sleep 1
done

sleep 1
kill -INT "$EVAL_PID" 2>/dev/null || true
for _ in {1..10}; do kill -0 "$EVAL_PID" 2>/dev/null || break; sleep 0.5; done
kill -KILL "$EVAL_PID" 2>/dev/null || true
EVAL_STATUS=0
wait "$EVAL_PID" 2>/dev/null || EVAL_STATUS=$?

# Quiesce physics and sensors before launch signals its children. Directly
# stopping the Gazebo 8 server from a transport callback can race teardown.
"$REAL_GZ" service -s "/world/$TASK/control" --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 2000 --req 'pause: true' > "$OUT_DIR/pause.log" 2>&1 || true
sleep 0.5
kill -INT "$SIM_PID" 2>/dev/null || true
for _ in {1..40}; do kill -0 "$SIM_PID" 2>/dev/null || break; sleep 0.25; done
if kill -0 "$SIM_PID" 2>/dev/null; then echo "Forced shutdown" >> "$OUT_DIR/launch.log"; kill -TERM -- -"$SIM_PID" 2>/dev/null || true; fi
sleep 1
kill -KILL -- -"$SIM_PID" 2>/dev/null || true
wait "$SIM_PID" 2>/dev/null || true

echo "=== COMPLETED=$COMPLETED ==="
grep -E 'Started|Autonomous|Final approach|FINAL:|Navigation State|TASK |Distance:|Max lateral|Execution time|OBSTACLE|PATH CLEAR' "$OUT_DIR/launch.log" | tail -n 50 || true
echo "=== GROUND-TRUTH AUDIT ==="
cat "$OUT_DIR/report.json" 2>/dev/null || cat "$OUT_DIR/eval.log"
if grep -qE 'Forced shutdown|Traceback|\[ERROR\]' "$OUT_DIR/launch.log"; then echo "Launch error"; exit 1; fi
[[ "$EVAL_STATUS" == 0 && "$COMPLETED" == 1 && -s "$OUT_DIR/report.json" ]] || exit 1
python3 -c 'import json, sys
report = json.load(open(sys.argv[1]))
if not report["finish_verified"]:
    sys.exit("Ground truth did not confirm a stable stop across x=10 m")
if report["task"] == "task2":
    states = [s["state"] for s in report["state_history"]]
    if states != ["FOLLOW_RIGHT", "CHANGE_LEFT", "FOLLOW_LEFT", "CHANGE_RIGHT", "FOLLOW_RIGHT_FINAL", "FINISHED"]:
        sys.exit("Incomplete lane change sequence")
    if not all((report[k] or 0)>0 for k in ("min_obs1_clearance_m", "min_obs2_clearance_m")):
        sys.exit("Obstacle clearance not verified")
if report["outer_tape_touches"] or report["middle_tape_touches_following"]:
    sys.exit("Tape contact detected")
if not report["localization"]:
    sys.exit("Missing or incomplete timestamped pose coverage")' "$OUT_DIR/report.json"
