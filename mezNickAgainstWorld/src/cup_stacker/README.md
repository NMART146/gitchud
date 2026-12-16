# cup_stacker - odometry-driven three-cup pyramid (no Nav2, no AMCL, no TF, no robot clock)

Why it exists: every Nav2 run died inside Nav2 (planner/controller/goal checker aborts) and the base never moved.
This package drives the base itself from `/odom`, with a small Ackermann pure-pursuit controller, and reports
loudly when the wheels do not respond. It never uses ROS time or TF, so the 1970 clock is irrelevant.

World frame = your old map frame. The robot is assumed to be at `start_pose` when you press start; from then on
position = start_pose + odometry change. Cup and pyramid coordinates are in that same frame.

## Flow
1. wait for `/cup_stacker/start`
2. for each cup 1,2,3 (two attempts each):
   * **drive:** plan the shortest forward-only (Dubins) path to a spot 0.45 m from the cup, arriving pointing at it, and follow it
     (no staging stops, no wandering; the path planner knows the car cannot turn on the spot)
   * **measure:** stand still, take the median of several camera detections (world coordinates), creep forward if the cup is not seen
   * **final move:** one exact straight move so the cup ends up `pick_range` away, then pick (hover, lower, close, lift)
   * **verify:** back off 0.18 m, look at the floor spot; cup still there = failed grab, retry
3. **place:** if the pyramid slot is already within the arm's reach in front of the robot (bearing within 60 deg), place without driving;
   otherwise plan the shortest path to a pose from which it is (the arm's rotation joint absorbs up to ~55 deg), place, reverse 0.20 m
4. every failure is logged and the mission **continues**; the last line lists per-cup results.

## Files
| file | job |
|---|---|
| `geometry.py`, `arm_kin.py` | pure math (poses, pure-pursuit, detours, arm IK) |
| `motion.py`, `dubins.py` | pure pursuit, path following, `drive_straight`, stuck detection; Dubins shortest-path planner |
| `arm.py` | pick / place / stow sequences |
| `mission.py` | the state machine and all default parameters |
| `ros_io.py`, `stack_node.py` | ROS glue + the `/cup_stacker/start` and `/cancel` services |
| `base_test.py`, `arm_tool.py`, `preflight.py` | bench tools (see below) |
| `arm_bridge.py`, `cup_vision.py` | copies of your `arm_control` and `cv4cups` nodes, renamed so they never clash |
| `config/stack.yaml`, `launch/stack_launch.py` | settings and launch |
| `test/` | simulator tests (run on any PC with `python3 test/sim_mission_test.py`) |

## Quick start (everything is in this folder)
```
# PC (PowerShell): copy everything to the bot
scp -r C:\Users\Administrator\Documents\robotics\resources\ClaudeAttempt\src\* ubuntu@192.168.55.1:~/nickMezTest/src/
# bot, once:
bash ~/nickMezTest/src/cup_stacker/scripts/setup_bot.sh
# bot, every session (Ctrl-C to stop):
bash ~/nickMezTest/src/cup_stacker/scripts/run_all.sh
# second terminal:   source ~/nickMezTest/install/setup.zsh   then the tests / start commands below
```
`rosbot_msgs` and the sensor launch are now included, so the old `rosbot` package is NOT needed.

## Setup on the robot (once) - manual version
```
cd ~/nickMezTest/src                      # your existing workspace (must already contain rosbot_msgs)
# copy the cup_stacker folder here, e.g. from the PC:
#   scp -r ...\ClaudeAttempt\src\cup_stacker ubuntu@192.168.55.1:~/nickMezTest/src/
cd ~/nickMezTest
source /opt/ros/humble/setup.zsh
colcon build --symlink-install --packages-select cup_stacker
source install/setup.zsh
```
Tip: because of `--symlink-install`, edits to `config/stack.yaml` take effect after restarting the launch, no rebuild.

## Every test session
Do NOT run `full_system_launch.py` (Nav2, sequencer, manager, ik_node ...). Leave the factory bringup alone.
```
# terminal A - lidar + camera only
source /opt/ros/humble/setup.zsh; source ~/nickMezTest/install/setup.zsh
source ~/third_party/orbbec_ws/install/setup.zsh      # if the camera package is not found
ros2 launch cup_stacker sensors_launch.py

# terminal B - arm bridge + cup detector + mission node (it only waits, nothing moves)
source /opt/ros/humble/setup.zsh; source ~/nickMezTest/install/setup.zsh
ros2 launch cup_stacker stack_launch.py

# terminal C - tools
source /opt/ros/humble/setup.zsh; source ~/nickMezTest/install/setup.zsh
ros2 node list | grep -E "bt_navigator|controller_server|velocity_smoother|amcl|sequencer|manager_node|ik_node|nav_manager"
#   ^ must print nothing. If it prints names, Ctrl-C the terminal that started them.
ros2 run cup_stacker preflight                 # read-only: shows what is missing
ros2 run cup_stacker base_test probe           # read-only: who listens to /cmd_vel?
ros2 run cup_stacker base_test speeds          # moves a few cm; finds the minimum working speed
ros2 run cup_stacker base_test turn            # moves a few cm; finds steering sign and gain
ros2 run cup_stacker arm_tool table            # read-only: reachable arm points
ros2 run cup_stacker arm_tool stow             # arm moves to the stow pose
```
Put the numbers `base_test` prints into `config/stack.yaml` (`min_speed`, `yaw_gain`), restart terminal B, then:
```
# robot on the floor at start_pose (x -3.69, y -2.65, facing 37 deg), hand on the power switch
ros2 service call /cup_stacker/start std_srvs/srv/Trigger
ros2 service call /cup_stacker/cancel std_srvs/srv/Trigger      # stop at any time
```
Terminal B prints every step. Send me terminal B's output plus the `base_test` and `preflight` output.

## Things you may need to tune (all in `config/stack.yaml`)
* `stow_angles` - raw servo degrees. If the stow pose looks wrong use `arm_tool raw R J1 J2 J3 W G` until it looks right, then paste the angles.
* `lidar_forward_deg` - if the guard stops the robot for no reason or never stops, set `use_guard: false` or fix the angle.
* `pick_range`, `pick_lateral_offset`, `pick_vertical_offset` - same meaning as in your old sequencer.
* `pyramid_origin` - centre of the two bottom cups. Default is free floor 0.5 m beyond cup 1 on your map.

## Offline tests (no robot)
```
python3 test/sim_motion_test.py      # controller reaches goals ahead/side/behind, reverses, detects dead motors
python3 test/sim_mission_test.py     # whole mission with a simulated base, camera, arm (normal / blind / dead motors)
python3 test/stub_ros_test.py        # the ROS node code against stub ROS modules
```
