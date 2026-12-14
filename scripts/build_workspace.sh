#!/usr/bin/env bash
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

source /opt/ros/humble/setup.bash

cd "$ROOT"

colcon build --symlink-install \
--packages-select \
autodrive_f1tenth \
f1tenth_global_planner \
f1tenth_pid_controller
