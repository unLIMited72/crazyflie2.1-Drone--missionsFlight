#!/usr/bin/env bash
# No arguments: offline check. --fly: real DRY_RUN flight, followed by landing.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
source /opt/ros/humble/setup.bash
source "$root/install/setup.bash"
export ROS_LOG_DIR="$root/results/aruco_drop_ros"
if [ "$#" -eq 0 ]; then set -- --check; fi
exec ros2 run crazyflie_aruco_drop_test experiment "$@"
