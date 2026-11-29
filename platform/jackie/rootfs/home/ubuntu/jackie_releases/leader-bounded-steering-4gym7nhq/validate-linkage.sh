#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
JACKIE_GUARDED_ROOT=/home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh
export AMENT_PREFIX_PATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_base:$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_base/lib:$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$JACKIE_GUARDED_ROOT/guarded_install/champ_msgs/local/lib/python3.10/dist-packages:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
export AMENT_PREFIX_PATH="/home/ubuntu/jackie_releases/champ-stance-hold-azj94bix/champ_base:/home/ubuntu/jackie_releases/champ-stance-hold-azj94bix/champ:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/home/ubuntu/jackie_releases/champ-stance-hold-azj94bix/champ_base/lib:$LD_LIBRARY_PATH"
export AMENT_PREFIX_PATH="/home/ubuntu/jackie_releases/leader-bounded-steering-4gym7nhq/champ_base:/home/ubuntu/jackie_releases/leader-bounded-steering-4gym7nhq/champ:$AMENT_PREFIX_PATH"
export LD_LIBRARY_PATH="/home/ubuntu/jackie_releases/leader-bounded-steering-4gym7nhq/champ_base/lib:$LD_LIBRARY_PATH"
ldd -r /home/ubuntu/jackie_releases/leader-bounded-steering-4gym7nhq/champ_base/lib/champ_base/quadruped_controller_node
ldd -r /home/ubuntu/jackie_releases/leader-bounded-steering-4gym7nhq/champ_base/lib/libquadruped_controller.so
