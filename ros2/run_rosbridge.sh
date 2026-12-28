#!/bin/bash
# Starts rosbridge with the seq-tolerant rosbridge_library produced by
# setup_rosbridge_patch.sh. Run that script once before using this one.
# Note: -u is deliberately omitted. ROS's setup.bash dereferences
# unset variables (AMENT_TRACE_SETUP_FILES etc.) and would abort under it.
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DIST=${ROS_DISTRO:-humble}

if [ ! -d "$HERE/rosbridge_patched/rosbridge_library" ]; then
    echo "Patched rosbridge_library missing. Run first:" >&2
    echo "  $HERE/setup_rosbridge_patch.sh" >&2
    exit 1
fi

source "/opt/ros/$DIST/setup.bash"
export PYTHONPATH="$HERE/rosbridge_patched:${PYTHONPATH:-}"
exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml "$@"
