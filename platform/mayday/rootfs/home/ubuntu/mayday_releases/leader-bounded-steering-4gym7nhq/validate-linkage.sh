#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
MAYDAY_RELEASE_ROOT=/home/ubuntu/mayday_releases/continuous-walking-pnt7y3mh
MAYDAY_CHAMP_INSTALL="$MAYDAY_RELEASE_ROOT/champ_install"
export AMENT_PREFIX_PATH="$MAYDAY_CHAMP_INSTALL/champ_base:$MAYDAY_CHAMP_INSTALL/champ_msgs:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$MAYDAY_CHAMP_INSTALL/champ_base/lib:$MAYDAY_CHAMP_INSTALL/champ_msgs/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$MAYDAY_CHAMP_INSTALL/champ_msgs/local/lib/python3.10/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
export AMENT_PREFIX_PATH="/home/ubuntu/mayday_releases/champ-stance-hold-azj94bix/champ_base:/home/ubuntu/mayday_releases/champ-stance-hold-azj94bix/champ:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/home/ubuntu/mayday_releases/champ-stance-hold-azj94bix/champ_base/lib:$LD_LIBRARY_PATH"
export AMENT_PREFIX_PATH="/home/ubuntu/mayday_releases/leader-bounded-steering-4gym7nhq/champ_base:/home/ubuntu/mayday_releases/leader-bounded-steering-4gym7nhq/champ:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/home/ubuntu/mayday_releases/leader-bounded-steering-4gym7nhq/champ_base/lib:$LD_LIBRARY_PATH"
ldd -r /home/ubuntu/mayday_releases/leader-bounded-steering-4gym7nhq/champ_base/lib/champ_base/quadruped_controller_node
ldd -r /home/ubuntu/mayday_releases/leader-bounded-steering-4gym7nhq/champ_base/lib/libquadruped_controller.so
