#!/bin/bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=1
export MAKEFLAGS=-j1
export PYTHONDONTWRITEBYTECODE=1
exec nice -n 15 colcon --log-base /home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/maintenance-build-log build --base-paths /home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/src --build-base /home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/build --install-base /home/ubuntu/jackie_releases/continuous-walking-pnt7y3mh/guarded_install --packages-select champ_msgs champ_base --executor sequential --cmake-force-configure --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=OFF
