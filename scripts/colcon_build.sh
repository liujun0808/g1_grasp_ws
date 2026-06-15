#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/foxy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
