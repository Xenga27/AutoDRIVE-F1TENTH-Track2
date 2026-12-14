#!/usr/bin/env bash
set -e
set -o pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"

export ROS_DOMAIN_ID=120
export RCUTILS_COLORIZED_OUTPUT=0

mkdir -p "$HOME/track2_submission"

ros2 launch f1tenth_pid_controller pid_control_launch.py \
params_file:="$ROOT/waypoints/pid_track2_v10.yaml" \
waypoints_csv_path:="$ROOT/waypoints/racing_line_v10_constant.csv" \
2>&1 | tee "$HOME/track2_submission/pid_race.log"
