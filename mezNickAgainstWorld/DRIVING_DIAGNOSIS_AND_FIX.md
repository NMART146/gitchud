# JetRover cup-stacking: diagnosis and drive-path correction

## What could be established from this source

The last revision changed the **cup estimate navigation goal**: rather than navigating to the estimated cup center, it attempts to reach a staging waypoint 0.50 m away. This is intentional collision avoidance, but it may be unplannable (inside an inflated costmap or require a turn an Ackermann robot cannot make), especially near a wall. It may also do *no initial driving at all* when a detection is already available or the robot is inside the staging radius. The original logs showing a fixed remaining distance also do not prove the base driver receives motor commands.

Nav2 command flow in this source is `controller_server/behavior_server -> /cmd_vel_nav -> velocity_smoother -> /cmd_vel -> odom_publisher` (the actual hardware motor interface is external to this ZIP). The ROS2 topic graph can look connected even if the hardware driver is disabled or not forwarding commands.

**We cannot determine a single physical cause of no motion without running the robot or seeing Nav2 and `/cmd_vel`/`/odom` while the goal is active.** This patch addresses clear source-level navigation ambiguity and makes the next failure diagnosable without bypassing collision detection.

## Changes

- `delivery_sequencer/.../sequencer.py`: when a matching cup is *already visible*, skip the potentially unplannable estimate-only staging navigation and move into the measured cup stand-off phase. The final approach still requires valid tracking, IK, and clearance checks. Log current map pose, cup estimate, staging waypoint, final waypoint and distances. Do **not** simply drive through the cup.
- `delivery_sequencer/launch/full_system_launch.py`: explicitly launch the local Nav2 packages with `use_composition=false` for clear controller/smoother lifecycle logs and consistent remappings.
- `rosbot_nav/launch/bringup_launch.py`: use non-composed bringup by default (can be overridden with a launch arg).
- `rosbot_nav/params/nav2_params.yaml`: use 10 cm general Nav2 goal tolerance instead of 5 cm, leaving independent cup/pyramid clearance and drop-off checks in the sequencer. Too-tight tolerance can cause unnecessary Nav2 aborts for an Ackermann vehicle.
- `rosbot/rosbot/velocity_diagnostic.py`: collects 5 seconds of command and odometry samples and explicitly distinguishes (1) no Nav2 commands; (2) no smoother output; (3) no driver subscriber; and (4) commanded motion with no reported movement. **Read only.**

## Install (from any workspace root)

1. Stop ALL previous Nav2 and cup-stacking launches, including manually started `manager_node` processes.
2. Back up the currently working `src` folder before overwriting. This ZIP is based on the latest previously generated source archive, not a new capture from the robot.
3. Extract the new `src` tree, merge your actual calibrated `config/pyramid.yaml` and any newer local edits, then build in a fresh terminal:

```bash
source /opt/ros/humble/setup.zsh
source ~/third_party/orbbec_ws/install/local_setup.zsh
colcon build --symlink-install
source install/setup.zsh
ros2 launch delivery_sequencer full_system_launch.py
```

4. Before moving, check map/LiDAR alignment, obstacle clearance, and the starting pose. With the robot supervised and a goal active, in a second sourced terminal:

```bash
ros2 action info /stack_cups           # One action server
ros2 lifecycle get /controller_server
ros2 lifecycle get /velocity_smoother
ros2 topic info /cmd_vel -v             # Hardware subscriber should exist
ros2 run rosbot velocity_diagnostic
```

**If Nav2 reports "Starting point in lethal space" or "failed to create feasible plan", do not disable the costmaps.** Correct AMCL pose, robot footprint, staging waypoint or genuine obstructions. If `/cmd_vel` has nonzero commands but wheels do not move, check motor control hardware and odometry driver: this source ZIP does not contain those device internals.

## Resulting sequence

1. Manager selects the requested cup estimate.
2. If the cup is already visible in the correct map region, bypass estimate-only drive; otherwise navigate to an obstacle-aware staging waypoint 0.50 m from the estimated center (never the center).
3. Track the measured cup, attempt a final waypoint about 0.32 m from its center, and stop early only when arm IK/reach and 0.28 m minimum base clearance checks pass.
4. Freeze a validated grasp target, run the arm pickup, and require the pickup action result to be successful.
5. Only then navigate to the configured pyramid pose, confirm final position/heading, place, and repeat.

Action success currently means commanded arm execution succeeded, not verified physical grip; do not assume a cup is held without additional sensing.
