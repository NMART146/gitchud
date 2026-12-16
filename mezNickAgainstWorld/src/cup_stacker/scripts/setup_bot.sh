#!/usr/bin/env bash
# Run ON THE BOT once after copying src/ to ~/nickMezTest/src :   bash ~/nickMezTest/src/cup_stacker/scripts/setup_bot.sh
set -e
WS=${1:-$HOME/nickMezTest}
source /opt/ros/humble/setup.bash
[ -f "$HOME/ros2_ws/install/setup.bash" ] && source "$HOME/ros2_ws/install/setup.bash"
[ -f "$HOME/third_party/third_party_ws/install/setup.bash" ] && source "$HOME/third_party/third_party_ws/install/setup.bash"
[ -f "$HOME/third_party/orbbec_ws/install/setup.bash" ] && source "$HOME/third_party/orbbec_ws/install/setup.bash"
cd "$WS"
colcon build --symlink-install --packages-select rosbot_msgs cup_stacker
echo
echo "Built. Hardware check:"
lsusb | grep -E "Orbbec|55d4" || echo "  !! board or camera missing from lsusb - check the robot's power switch and USB cables"
ls /dev/ttyACM* 2>/dev/null || echo "  !! no /dev/ttyACM* (motor/arm board)"
ros2 node list 2>/dev/null | grep -q ros_robot_controller && echo "  ros_robot_controller is running" || echo "  !! ros_robot_controller is NOT running"
echo "Next:  bash $WS/src/cup_stacker/scripts/run_all.sh"
