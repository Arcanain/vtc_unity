#!/bin/bash
# Repeats the 50 m run and records the pose error of each one.
#
# Usage: run_trials.sh COUNT OUTPUT_DIR
# Before: start Unity, rosbridge, and source the robot workspace.
# Between runs the robot is driven back to the start with the ground truth.
# The map server occasionally fails to activate, and then the robot never moves.
# The nodes are restarted in that case, and the restarts are counted.
set -eo pipefail

COUNT=${1:?Usage: run_trials.sh COUNT OUTPUT_DIR}
OUT=${2:?Usage: run_trials.sh COUNT OUTPUT_DIR}
ROS2_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STARTUP_TIME=6
MAP_TIMEOUT=10
MAX_STARTS=3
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

start_nodes() {
    # Starts the launch file and succeeds once the map server is active.
    local log=$1
    ros2 launch "$ROS2_DIR/launch/walkway_autorun.launch.py" rviz:=false > "$log" 2>&1 &
    PIDS+=($!)
    for _ in $(seq $((MAP_TIMEOUT * 2))); do
        if grep -q 'Managed nodes are active' "$log"; then return 0; fi
        sleep 0.5
    done
    return 1
}

mkdir -p "$OUT"
completed=0
restarts=0
for i in $(seq "$COUNT"); do
    echo "== run $i / $COUNT"
    python3 "$ROS2_DIR/tools/return_to_start.py"

    started=false
    for n in $(seq "$MAX_STARTS"); do
        if start_nodes "$OUT/run$i.launch.log"; then started=true; break; fi
        echo "map server did not activate (start $n / $MAX_STARTS)"
        stop_nodes
        mv "$OUT/run$i.launch.log" "$OUT/run$i.failed_start$n.launch.log"
        restarts=$((restarts + 1))
    done
    if [ "$started" = false ]; then continue; fi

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
echo "== $completed / $COUNT runs passed the goal, $restarts failed starts"
[ "$completed" -eq "$COUNT" ]
