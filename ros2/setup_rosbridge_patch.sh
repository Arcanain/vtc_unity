#!/bin/bash
# Creates a patched copy of rosbridge_library next to this script.
#
# ROS# (RosSharp), which this project uses for all Unity <-> ROS traffic, sends
# ROS 1 style headers containing a "seq" field. std_msgs/Header has no such
# field in ROS 2, so rosbridge rejects every message that carries a header:
#
#   [ERROR] [rosbridge_websocket]: [id: /imu] publish:
#           Message type sensor_msgs/Imu does not have a field header.seq
#
# The patch makes rosbridge ignore "seq" only. Every other unknown field still
# raises, so real mistakes are not hidden. Nothing under /opt/ros is modified;
# run_rosbridge.sh puts this copy first on PYTHONPATH.
set -euo pipefail

DIST=${ROS_DISTRO:-humble}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEST="$HERE/rosbridge_patched"

SRC=""
for c in "/opt/ros/$DIST/local/lib/python3.10/dist-packages/rosbridge_library" \
         "/opt/ros/$DIST/lib/python3.10/site-packages/rosbridge_library"; do
    [ -d "$c" ] && SRC="$c" && break
done
if [ -z "$SRC" ]; then
    echo "rosbridge_library not found. Install it with:" >&2
    echo "  sudo apt install ros-$DIST-rosbridge-suite" >&2
    exit 1
fi

rm -rf "$DEST"
mkdir -p "$DEST"
cp -r "$SRC" "$DEST/"
echo "Copied $SRC"

python3 - "$DEST/rosbridge_library/internal/message_conversion.py" <<'PY'
import sys
path = sys.argv[1]
src = open(path).read()
old = """        # Raise an exception if the msg contains a bad field
        if field_name not in inst_fields:
            raise NonexistentFieldException(roottype, field_stack)"""
new = """        # Raise an exception if the msg contains a bad field
        if field_name not in inst_fields:
            # ROS# (RosSharp) sends ROS1-style headers containing "seq",
            # which does not exist in ROS2's std_msgs/Header. Ignore it
            # instead of rejecting the whole message.
            if field_name == "seq":
                continue
            raise NonexistentFieldException(roottype, field_stack)"""
if new in src:
    print("Already patched.")
elif src.count(old) == 1:
    open(path, "w").write(src.replace(old, new))
    print("Patched message_conversion.py")
else:
    sys.exit("Unexpected message_conversion.py layout; patch manually.")
PY

echo "Done. Start rosbridge with: $HERE/run_rosbridge.sh"
