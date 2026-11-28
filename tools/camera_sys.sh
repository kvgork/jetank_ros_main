#!/usr/bin/env bash
# Start the CSI stereo camera under SYSTEM ROS2 (/opt/ros/humble + install_sys).
#
# The pixi OpenCV has no GStreamer backend, so the camera cannot run from a pixi
# task; and a pixi task hands down pixi's library/Python paths. This script
# therefore re-executes in a clean environment (env -i). Same command as
# tools/robot_check.py uses to start the camera.
#
#   bash src/jetank_ros_main/tools/camera_sys.sh [launch args...]
#   bash src/jetank_ros_main/tools/camera_sys.sh --build   # build_sys/install_sys
set -euo pipefail

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$SELF_DIR/../../.." && pwd)"        # src/jetank_ros_main/tools -> workspace
TOPICS="$SELF_DIR/../config/topics.yaml"

# Camera namespace = first segment of sock_detector.input_image_topic.
NS="$(sed -n 's/^[[:space:]]*input_image_topic:[[:space:]]*\/\([^\/[:space:]]*\)\/.*/\1/p' "$TOPICS" | head -n1)"
NS="${NS:-stereo_camera}"

ENVV=(
  "HOME=$HOME"
  "USER=${USER:-$(id -un)}"
  "PATH=/usr/bin:/bin"
  "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}"
)
if [ -n "${RMW_IMPLEMENTATION:-}" ]; then
  ENVV+=("RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION")
fi

if [ "${1:-}" = "--build" ]; then
  shift
  exec env -i "${ENVV[@]}" bash -c '
    cd "$1" && shift
    source /opt/ros/humble/setup.bash
    exec colcon build --packages-select jetank_perception \
      --build-base build_sys --install-base install_sys "$@"
  ' _ "$WS" "$@"
fi

exec env -i "${ENVV[@]}" bash -c '
  ws="$1"; ns="$2"; shift 2
  cd "$ws"
  source /opt/ros/humble/setup.bash
  source "$ws/install_sys/setup.bash"
  exec ros2 launch jetank_perception stereo_camera.launch.py \
    namespace:="$ns" publish_camera_transforms:=false "$@"
' _ "$WS" "$NS" "$@"
