#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/foxy/setup.bash
if [ -f install/setup.bash ]; then
  source install/setup.bash
fi

ros2 launch g1_grasp_bringup grasp_pipeline.launch.py dry_run:=true
