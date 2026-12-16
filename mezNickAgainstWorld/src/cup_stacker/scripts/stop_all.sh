#!/usr/bin/env bash
# Stops everything this project (or the old Nav2 project) started, then checks for duplicates.
# Leaves the factory bringup alone: odom_publisher, ekf_filter_node, imu_calib, imu_filter,
# ros_robot_controller, robot_state_publisher, joint_state_publisher.
source /opt/ros/humble/setup.bash
PATTERNS=(
  "ros2 launch cup_stacker" "ros2 launch rosbot" "ros2 launch delivery_sequencer" "full_system_launch"
  "lib/cup_stacker/" "cup_stacker/stack" "base_test" "arm_tool"
  "sllidar_node" "scan_to_scan_filter_chain" "component_container" "orbbec" "depth_cam"
  "lib/rosbot_arm/" "lib/delivery_sequencer/" "lib/nav_manager/" "lib/node/cv4cups"
  "nav2_" "bt_navigator" "controller_server" "planner_server" "velocity_smoother" "amcl" "map_server"
  "lifecycle_manager" "behavior_server" "waypoint_follower" "smoother_server" "rviz2"
)
for sig in INT TERM KILL; do
  for p in "${PATTERNS[@]}"; do pkill -"$sig" -f "$p" 2>/dev/null; done
  sleep 2
done
ros2 daemon stop >/dev/null 2>&1
sleep 1
ros2 daemon start >/dev/null 2>&1
sleep 3
echo
echo "Nodes still alive (should only be the factory ones):"
ros2 node list 2>/dev/null | sort | uniq -c
echo
if ros2 node list 2>/dev/null | sort | uniq -d | grep -q .; then
  echo "!! duplicate node names above (count > 1). Run this script again; if it persists, reboot the bot."
else
  echo "No duplicate node names."
fi
ros2 node list 2>/dev/null | grep -q ros_robot_controller || echo "!! ros_robot_controller is not running (motors and arm will not work)"
