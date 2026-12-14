#!/usr/bin/env bash
set -e

ROOT="$(cd "$(dirname "$0")/.." && pwd)"

sudo apt update

sudo apt install -y \
git \
rsync \
python3-pip \
python3-colcon-common-extensions \
python3-rosdep \
python3-numpy \
python3-scipy \
python3-matplotlib \
python3-yaml \
python3-pil \
python3-tk \
ros-humble-tf2-ros \
ros-humble-tf2-geometry-msgs \
ros-humble-nav2-map-server \
ros-humble-rviz2 \
ros-humble-rosbag2-storage-default-plugins

source /opt/ros/humble/setup.bash

if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi

rosdep update

cd "$ROOT"

rosdep install --from-paths src --ignore-src -r -y

echo "SUCCESS: Controller dependencies installed"

# AutoDRIVE ROS2 Bridge dependencies
sudo apt install -y \
ros-humble-cv-bridge \
ros-humble-tf-transformations \
ros-humble-sensor-msgs \
ros-humble-geometry-msgs \
ros-humble-std-msgs \
python3-pil

python3 -m pip install --user \
-r "$ROOT/requirements-bridge.txt"

echo "SUCCESS: AutoDRIVE Bridge dependencies installed"
