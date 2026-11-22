#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
MAYDAY_CHAMP_INSTALL="/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/champ_install"
export AMENT_PREFIX_PATH="$MAYDAY_CHAMP_INSTALL/champ_base:$MAYDAY_CHAMP_INSTALL/champ_msgs:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$MAYDAY_CHAMP_INSTALL/champ_base/lib:$MAYDAY_CHAMP_INSTALL/champ_msgs/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$MAYDAY_CHAMP_INSTALL/champ_msgs/local/lib/python3.10/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
exec /usr/bin/python3 -u "/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh/bridge/app.py"
