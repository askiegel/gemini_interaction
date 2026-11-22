#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
JACKIE_GUARDED_ROOT=/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh
export AMENT_PREFIX_PATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_base:$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_base/lib:$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs/local/lib/python3.10/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -u "$JACKIE_GUARDED_ROOT/bridge/app.py"
