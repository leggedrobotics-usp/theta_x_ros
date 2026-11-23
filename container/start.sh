#!/bin/bash
set -eo pipefail
rm -f /run/camera-start.json
: "${CAMERA_IMAGE:?Set CAMERA_IMAGE to the configured image reference}"
: "${FASTRTPS_DEFAULT_PROFILES_FILE:?Set the Fast DDS profile path}"
[[ -r "$FASTRTPS_DEFAULT_PROFILES_FILE" ]] || { echo 'Fast DDS profile is unreadable' >&2; exit 1; }
cmp -s "$FASTRTPS_DEFAULT_PROFILES_FILE" /opt/camera/dds/loopback.xml || {
    echo 'Stage 1 requires the checked loopback Fast DDS profile' >&2
    exit 1
}
[[ "${RMW_IMPLEMENTATION:-}" == rmw_fastrtps_cpp ]] || {
    echo 'Stage 1 requires rmw_fastrtps_cpp' >&2
    exit 1
}
[[ "${ROS_DOMAIN_ID:-}" == 93 ]] || { echo 'Stage 1 requires ROS_DOMAIN_ID=93' >&2; exit 1; }
case "${JETSON_CHECK:-1}" in
    0)
        # The managed MCAP recorder has no camera or Jetson device access.
        [[ "${CAMERA_TEST_MODE:-0}" == 1 ||
            ( "$#" == 1 && "$1" == /opt/camera_ws/install/lib/theta_x_ros/camera_mcap_recorder ) ]] || {
            echo 'JETSON_CHECK=0 is test-only (requires CAMERA_TEST_MODE=1)' >&2
            exit 1
        }
        ;;
    1) ;;
    *) echo 'JETSON_CHECK must be 0 or 1' >&2; exit 1 ;;
esac
if [[ "${JETSON_CHECK:-1}" == 1 ]]; then
    [[ "${LD_LIBRARY_PATH:-}" == /usr/lib/aarch64-linux-gnu ]] || {
        echo 'Set LD_LIBRARY_PATH=/usr/lib/aarch64-linux-gnu before opening a camera' >&2
        exit 1
    }
    # L4T CSV injection can rewrite the configured value from all to void.
    # The plugin checks below verify that the runtime actually supplied the libraries.
    case "${NVIDIA_VISIBLE_DEVICES:-}" in
        all|void) ;;
        *) echo 'Set NVIDIA_VISIBLE_DEVICES=all on the container' >&2; exit 1 ;;
    esac
    for element in nvv4l2decoder nvjpegenc; do
        gst-inspect-1.0 "$element" >/dev/null
        printf '%s loads\n' "$element"
    done
fi
python3 - <<'PY'
import hashlib
import json
import os
from pathlib import Path

profile = Path(os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"])
record = {
    "image": os.environ["CAMERA_IMAGE"],
    "profile_path": str(profile),
    "profile_sha256": hashlib.sha256(profile.read_bytes()).hexdigest(),
    "domain": int(os.environ["ROS_DOMAIN_ID"]),
    "ipc": os.readlink("/proc/self/ns/ipc"),
    "jetson_elements": ["nvv4l2decoder", "nvjpegenc"] if os.environ.get("JETSON_CHECK", "1") == "1" else [],
}
print(json.dumps(record), flush=True)
path = Path("/run/camera-start.tmp")
path.write_text(json.dumps(record) + "\n")
path.replace("/run/camera-start.json")
PY
# Session directories inherit the configured host group.
umask 0002
source /opt/ros/humble/setup.bash
source /opt/camera_ws/install/local_setup.bash
export THETA_START_RECORD=/run/camera-start.json
exec "$@"
