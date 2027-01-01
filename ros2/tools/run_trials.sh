#!/bin/bash
# Repeats the 50 m run and records the pose error of each one.
#
# Usage: run_trials.sh COUNT OUTPUT_DIR
# Before: start Unity, rosbridge, and source the robot workspace.
# Between runs the robot is driven back to the start with the ground truth.
set -eo pipefail

COUNT=${1:?Usage: run_trials.sh COUNT OUTPUT_DIR}
OUT=${2:?Usage: run_trials.sh COUNT OUTPUT_DIR}
ROS2_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STARTUP_TIME=6
PIDS=()

stop_nodes() {
    # Each child leads its own process group, so nothing else is stopped.
    for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null || true; done
    for pid in "${PIDS[@]}"; do
        for _ in $(seq 50); do kill -0 -- "-$pid" 2>/dev/null || break; sleep 0.1; done
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    PIDS=()
}
trap stop_nodes EXIT
set -m

mkdir -p "$OUT"
completed=0
for i in $(seq "$COUNT"); do
    echo "== run $i / $COUNT"
    python3 "$ROS2_DIR/tools/return_to_start.py"

    ros2 launch "$ROS2_DIR/launch/walkway_autorun.launch.py" rviz:=false \
        > "$OUT/run$i.launch.log" 2>&1 &
    PIDS+=($!)
    python3 "$ROS2_DIR/tools/evaluate_run.py" "$OUT/run$i.csv" > "$OUT/run$i.txt" 2>&1 &
    evaluation=$!
    sleep "$STARTUP_TIME"
    # decision_control_node reads the keyboard, so it needs a terminal.
    script -qfc "ros2 run decision_controller decision_control_node" /dev/null \
        < <(sleep infinity) > "$OUT/run$i.decision.log" 2>&1 &
    PIDS+=($!)

    if wait "$evaluation"; then completed=$((completed + 1)); fi
    cat "$OUT/run$i.txt"
    stop_nodes
done
echo "== $completed / $COUNT runs passed the goal"
[ "$completed" -eq "$COUNT" ]
