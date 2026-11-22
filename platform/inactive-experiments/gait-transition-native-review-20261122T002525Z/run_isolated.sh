#!/bin/bash
set -eo pipefail
/usr/bin/ip link set lo up
source /opt/ros/humble/setup.bash
source /home/tkieg/mayday_acceptance_runs/continuous-walking-integration-3nhxso8y/ros-install/setup.bash
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 /home/tkieg/mayday_acceptance_runs/gait-transition-native-review-20261122T002525Z/worktree/native_ros_review.py
