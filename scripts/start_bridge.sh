#!/usr/bin/env bash
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/humble/setup.bash
source "$ROOT/install/setup.bash"

export ROS_DOMAIN_ID=120

ros2 launch autodrive_f1tenth simulator_bringup_headless.launch.py
