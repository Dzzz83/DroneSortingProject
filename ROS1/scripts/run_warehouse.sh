#!/usr/bin/env bash
# Launch the single loaded-navigation workflow; Unity is opened separately.
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(realpath "$SCRIPT_DIR/../..")"
fail() { echo "[FAIL] $*" >&2; exit 1; }
source "$SCRIPT_DIR/internal/config.sh"
select_ros_environment
check_ros_python_dependencies
[[ -f "$WORKSPACE/devel/setup.bash" ]] || fail 'Build the configured Catkin workspace first; see README.'
mkdir -p "$PROJECT_ROOT/ROS1/build"
exec flock -n "$PROJECT_ROOT/ROS1/build/warehouse.lock" "${ROS_RUNNER[@]}" -c '
    source /opt/ros/noetic/setup.bash
    source "$1/devel/setup.bash"
    shift
    export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
    unset ROS_HOSTNAME
    exec roslaunch drone_sorting warehouse.launch "$@"
' bash "$WORKSPACE" "$@"
