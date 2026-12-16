#!/usr/bin/env bash
# Starts lidar, camera, arm bridge, cup detector and the mission node (nothing moves until you send start).
WS=${1:-$HOME/nickMezTest}
source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
[ -f "$HOME/third_party/third_party_ws/install/setup.bash" ] && source "$HOME/third_party/third_party_ws/install/setup.bash"
[ -f "$HOME/third_party/orbbec_ws/install/setup.bash" ] && source "$HOME/third_party/orbbec_ws/install/setup.bash"
source "$WS/install/setup.bash"
exec ros2 launch cup_stacker all_launch.py
