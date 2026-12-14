#!/usr/bin/env bash
set -e

SIM_DIR="${SIM_DIR:-$HOME/AutoDrive-Track2-new}"

cd "$SIM_DIR"

./Autodrive-Track2.x86_64 \
-force-vulkan \
-screen-fullscreen 0 \
-screen-width 1280 \
-screen-height 720
