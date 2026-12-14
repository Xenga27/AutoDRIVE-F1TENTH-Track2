#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash

export ROS_DOMAIN_ID=120

mkdir -p "$HOME/track2_submission"
cd "$HOME/track2_submission"

ros2 bag record \
-o track2_v10_adaptive_$(date +%Y%m%d_%H%M%S) \
-s sqlite3 \
--compression-mode none \
--regex '^/autodrive/f1tenth_1/.*|^/tf$|^/tf_static$|^/clock$' \
--exclude '.*(camera|Camera|image|Image).*'
