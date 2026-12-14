# JetRover cup pickup / pyramid handoff — source-code repair

## Root causes in this uploaded source

1. **Collision-prone estimated waypoint.** `move_to_block_estimate()` used `estimated_x/y` directly as a `NavigateToPose` goal. Those coordinates identify the **cup center**, not a safe robot-base pose. Nav2 may still try to reach that point if detection is late/missing. That can collide with the cup and then abort.
2. **Detector/sequencer mismatch.** `cv4cups.py` only published `/imgCoord` (a plain `ImageCoord`). `sequencer.py` subscribed to `/cv4cups/cup_detections` (`BlockDetection`)—no matching publisher in the ZIP. This also prevented cancel-on-detection from working as intended.
3. **Only one red cup was selected.** The old detector chose one red contour using depth-cutoff filtering/leftmost fallback. That is unreliable for three same-color cups. Now each candidate cup gets a separate stamped `BlockDetection`; the sequencer matches its map position against the requested estimated XY.
4. **No physical stop boundary.** During final approach the feedback callback continued driving whenever IK failed, even after the base got dangerously close. New guard cancels navigation below a configurable minimum cup-center separation.
5. **Pickup handoff could be lost to camera timestamp expiry.** The target was recomputed after Nav2 stopped. Now the approved target is frozen once, and the robot's base position is checked to ensure it did not move more than 4 cm before commanding the arm.
6. **Place only begins if pick returns success.** The manager already invokes a *second* `FindAndPick(mode='place')` only after `FindAndPick(mode='pick')` succeeds. A pickup abort means the pyramid leg never starts. This remains a safety requirement. The place leg now verifies real map XY and heading before placing, instead of blindly trusting Nav2's result.
7. **Unlimited apparent lack of progress.** A stalled Nav2 attempt can now be canceled after 18 seconds without a 5 cm improvement in reported remaining distance, when feedback is provided. Nav2 may also abort earlier on blocked plans.

## Revised sequence

1. `/stack_cups` accepts a single goal, reads the three estimated cup positions and the one pyramid destination from `pyramid.yaml`.
2. Manager sends `FindAndPick(mode='pick')` for cup 1.
3. Sequencer **never drives to the cup center**. It selects a staging point **50 cm from the estimated center** along the robot-to-cup line, facing the cup. If already inside the staging distance it does not drive and briefly waits for a usable detection.
4. `cv4cups` publishes individual red-cup detections as `BlockDetection` on `/cv4cups/cup_detections` and continues publishing the legacy `/imgCoord`. Each detected point is the existing calibrated `base_footprint` estimate with the measured image timestamp.
5. Sequencer accepts only detections within **45 cm** of this cup's estimated map coordinate (avoid chasing a different red cup), cancels the staging trip and projects the observed cup to map and odom using TF.
6. Final approach stops **32 cm from the observed cup center**, or earlier if the existing IK and spare reach checks say pickup is possible. The base-to-center distance is guarded at **28 cm minimum**. If this safety distance is violated and the cup isn't safely graspable, the sequence cancels and aborts rather than trying to drive through it.
7. Once Nav2 stops, the sequencer freezes one valid arm target and its robot position, then sends `/pick`. A move of more than 4 cm before pickup causes an abort rather than a stale grasp.
8. Only after `/pick` reports `SUCCEEDED` does the pyramid manager set `delivery_pose` and `place_target` through `/sequencer/set_parameters` and send a separate `FindAndPick(mode='place')` goal.
9. The sequencer navigates to `pyramid_nav_pose`, cancels when within **10 cm** of the destination, and checks actual map position and heading (within **0.35 rad ≈ 20°**) before requesting `/place`. If physically blocked, it reports a meaningful failure and **never disables obstacle safety**.
10. When `/place` reports `SUCCEEDED`, the manager moves on to cup 2, then cup 3, with their distinct arm targets.

## Calibration prerequisites

- Stand-offs (`0.50`, `0.32`) and minimum clearance (`0.28`) are **initial values**, measured from `base_footprint` to **estimated cup center**, **not** from bumper/gripper to cup surface. Measure the JetRover's front overhang and cup radius; the physical collision margin can otherwise be inadequate.
- The detector uses its existing hard-coded camera-to-`base_footprint` transform matrix. It can be wrong if the camera mounting or stow changes. Verify `/cv4cups/cup_detections` against RViz and real-world measurements. Its red-mask sensitivity, depth alignment, and assumed cup radius (`0.037`) need validation. This revision does not recalibrate the camera.
- `pyramid.yaml` values are inherited from the upload and are **not newly measured or verified**. Especially verify all three cup map positions and the pyramid pose. Stacking requires more precision than the navigation tolerances alone can guarantee.
- The arm still reports success on completing commanded motion; it **does not confirm an actual grasp**. Do not infer a cup is physically held from `SUCCESS` alone.
- No collision avoidance or Nav2 costmap safety has been disabled. If a goal cannot be reached safely, the sequence aborts rather than driving through obstacles.

## Install

Copy the `src` folder into the chosen ROS2 workspace (backup first). In a clean shell from the workspace root:

```bash
source /opt/ros/humble/setup.zsh
source ~/third_party/orbbec_ws/install/local_setup.zsh  # if installed
colcon build --symlink-install --packages-up-to delivery_sequencer
source install/setup.zsh
ros2 launch delivery_sequencer full_system_launch.py
```

The camera executable is from the package `node`, so ensure it is built (`colcon build --symlink-install --packages-select node` if needed). Build all packages instead if dependencies are not installed.

## Validation, before any autonomous goal

```bash
ros2 action info /stack_cups             # exactly one server
ros2 action info /find_and_pick          # exactly one server
ros2 topic info /cv4cups/cup_detections -v # publisher cv4cups, subscriber sequencer
ros2 topic echo /cv4cups/cup_detections --once
ros2 topic echo /amcl_pose --once
```

Start by checking the sensor view with the stationary robot, then test **one cup** while supervised using:

```bash
ros2 action send_goal /find_and_pick rosbot_msgs/action/FindAndPick \
  "{mode: pick, estimated_x: YOUR_MEASURED_X, estimated_y: YOUR_MEASURED_Y, block_color: red}" --feedback
```

Do **not** use example placeholder coordinates. Next test an empty-hand place goal with a known safe arm target and pyramid approach, and only then enable the three-cup action. Don't run a second manager manually when `full_system_launch.py` already starts it.

Tune idle sequencer parameters via `ros2 param set /sequencer <parameter> <value>`; parameter changes do not persist unless added to launch or configuration. For example:

```bash
ros2 param get /sequencer cup_estimate_standoff
ros2 param get /sequencer cup_approach_standoff
ros2 param get /sequencer cup_min_center_clearance
ros2 param get /sequencer cup_match_radius
ros2 param get /sequencer dropoff_radius
```
