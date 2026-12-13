# Live Gazebo + MoveIt 2 Verification & Root-Cause Report

## 1. Executive Summary

All final acceptance criteria for the containerized ROS 2 Lyrical UR5e pick-and-place simulation passed end-to-end against live Gazebo (`gz-sim` + `gz_ros2_control`), MoveIt 2 (`move_group`), `joint_trajectory_controller`, TF2, vision detections, and Mosquitto MQTT:

- **Docker Build (`sclazcam-ros2_app:latest`)**: Succeeded cleanly (`task-733`).
- **Automated Test Suite (`colcon test`)**: **`29/29` passed** (`0` errors, `0` failures, `0` skipped, `71.33 s` in `task-738`).
- **Live Scenario 1 (`auto_start=true`)**: Reached `COMPLETED` (`HOME -> ... -> MOVE_TO_PLACE -> OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME -> COMPLETED`). `elbow_joint` max tracking error during `MOVE_TO_PLACE` was **`0.006448 rad`** (`2068` samples).
- **Live Scenario 2 (Repeated `START` Trigger)**: Reached `COMPLETED` identically after `self._core.reset()`. `elbow_joint` max tracking error during `MOVE_TO_PLACE` was **`0.006078 rad`** (`2044` samples).
- **Live Scenario 3 (Empty Grasp `/gripper/sim_object_present = false`)**: Triggered `RETRY_GRASP`, failed retry (`attempt=2`), retreated cleanly, and terminated in `ABORTED` (`CYCLE_3_LIFTED_EMPTY=False` — neither `LIFT_OBJECT` nor `MOVE_TO_PLACE` was ever entered).
- **Controller & Planning Totals**: `20/20` MoveIt goals `"Solution was found and executed."`, `20/20` `joint_trajectory_controller` `"Goal reached, success!"`, `0` `PLACE_APPROACH` planning failures, `0` `PATH_TOLERANCE_VIOLATED`, and clean `SIGINT` shutdown (`LAUNCH_EXIT_CODE=0`).

---

## 2. Runtime Configuration Verified

Queried live from `/pick_place_node` during `task-743`:
- `velocity_scaling`: `0.18`
- `acceleration_scaling`: `0.15`
- `motion_timeout_sec`: `60.0` (updated from `30.0` so `0.18` / `0.15` scaled trajectories and planning never time out prematurely)
- Controller path tolerance preserved unchanged (`ur_controllers.yaml`): `trajectory: 0.2`, `goal: 0.1` rad.

---

## 3. Root-Cause Analysis: Intermittent `PLACE_APPROACH` Failure & `VERIFY_GRIP` Race

### A. Why `PLACE_APPROACH` Intermittently Failed OMPL Planning
Diagnostics (`task-680`, `task-685`, `task-696`) captured the exact target pose, planning scene, and IK chain:

1. **Original `workbench_table` geometry**: Both `pick_place_workcell.sdf` (`workbench`) and `PickPlaceNode._publish_workbench_scene()` previously placed the table box `[0.70, 1.10, 0.12]` at `(0.50, 0.00, 0.06)` in `world` / `base_link`, spanning `x in [0.15, 0.85]`, `y in [-0.55, 0.55]`, `z in [0.00, 0.12]`.
2. **Exact collision at the natural forward IK branch (`task-696`)**:
   - At `PLACE_APPROACH` (`place_pose = (0.35, -0.35, 0.16)`, `tcp_offset_z_m = 0.14`, `retreat_distance_m = 0.12` -> `tool0` target `(0.35, -0.35, 0.42)`), KDL IK seeded cleanly in the forward elbow-up configuration produced:
     `[-1.0581, -1.5927, 1.7664, -1.7445, -1.5708, -1.0581]`
   - However, `/check_state_validity` returned **`valid=False`** with contact:
     `[('upper_arm_link', 'workbench_table', depth=0.0056 m)]` (`2.8 mm` at `PLACE`).
   - Because UR5e's shoulder offset (`~0.138 m`) + `upper_arm_link` collision radius at `shoulder_height = 0.1625 m` rotates into `+X` (`x > 0.15 m`) when `shoulder_pan = -1.0581 rad` (`-60.6 deg`), the underside of `upper_arm_link` clipped the `x = 0.15 m, z = 0.12 m` near edge of `workbench_table` by `5.6 mm`.
3. **KDL fallback to a `2π`-wrapped / elbow-flipped branch (`task-680`)**:
   - Because `avoid_collisions=True` rejected the colliding forward branch, KDL random-restarted and returned wrapped/flipped solutions such as:
     `[-3.6543, +4.2620, -1.1855, +1.6359, +4.7124, -3.6543]` or `[+2.6289, +4.7343, -1.7664, +4.8861, +1.5708, -0.5127]`
   - Transitioning from `IK_lift = [0.1441, -1.6044, +1.7391, -1.7055, -1.5708, 0.1441]` to `shoulder_lift = +4.26..+4.73 rad` required swinging `shoulder_lift` ~`6.0 rad` through `+1.57 rad` (down through the workbench) while flipping `elbow_joint` across `0` and wrapping `shoulder_pan` `-3.8 rad`. OMPL `RRTConnect` therefore intermittently exhausted `allowed_planning_time = 10.0 s` (`Unable to solve the planning problem`, `error_code=99999`).
4. **Targeted corrections applied**:
   - Shifted the workbench near edge from `x_min = 0.15 m` to `x_min = 0.25 m` (`pose x = 0.55`, box `[0.60, 1.10, 0.12]`, `x in [0.25, 0.85]`) consistently in [pick_place_workcell.sdf](file:///c:/Users/siddh/OneDrive/Desktop/sclazcam/ros2_ws/src/ur5e_pick_place/worlds/pick_place_workcell.sdf) and [pick_place_node.py](file:///c:/Users/siddh/OneDrive/Desktop/sclazcam/ros2_ws/src/ur5e_pick_place/ur5e_pick_place/pick_place_node.py). All workpieces (`workpiece_01` at `x=0.50`, `workpiece_02` at `x=0.45`) and the full `place_zone` (`x in [0.27, 0.43]`) remain cleanly supported on the table, while `/check_state_validity` confirmed `valid=True, contacts=[]` (`task-696`).
   - Updated `PickPlaceNode._compute_ik()` to try a forward elbow-up geometric seed when the initial KDL solution jumps far (`L1 > 4.0 rad`) and select the minimal joint-space distance valid IK solution, keeping `elbow_joint` smoothly on the positive elbow-up branch (`1.646 -> 2.001 rad`) across `MOVE_TO_PLACE`.

### B. Cycle 2 `VERIFY_GRIP` Pre-Close `IDLE` Race
In `task-719`, Cycle 1 passed, while Cycle 2 aborted during `VERIFY_GRIP` (`Unexpected gripper state during VERIFY_GRIP: IDLE`) immediately before `/gripper/state` reported `GRIP_VERIFIED`. `PickPlaceNode` slept `0.3 s` wall-clock after publishing `CLOSE` and read `/gripper/state` while `gripper_iodd_node` (`settling_delay_sec=0.4`) was still reporting `IDLE`. Updating `PickPlaceControllerCore.evaluate_grip_feedback()` in [pick_place_core.py](file:///c:/Users/siddh/OneDrive/Desktop/sclazcam/ros2_ws/src/ur5e_pick_place/ur5e_pick_place/pick_place_core.py) to return `'WAIT'` for `feedback.state in ('IDLE', 'OPENING', 'CLOSING')` ensures `VERIFY_GRIP` waits cleanly up to `gripper_timeout_sec` (`5.0 s`) for settled `CLOSED` / `GRIP_VERIFIED` feedback.

### C. Remaining `shoulder_lift_joint` Soft-Limiter Message
During execution (`task-743`), Gazebo logged:
```text
[gazebo-5] [ERROR] [gz_ros_control]: Command of at least one joint is out of limits (throttled log). Joint: 'shoulder_lift_joint', (actual: [Joint: 'shoulder_lift_joint', position: -1.459633, velocity: -0.000001, effort: 150.000000], command: [Joint: 'shoulder_lift_joint', position: -1.459634], limited: [Joint: 'shoulder_lift_joint', position: -1.456458]) with desired period : 0.010000 sec.
```
**Explanation**: `pick_place.launch.py` launches `ur_sim_control.launch.py` with `safety_limits:=true` (`soft_lower_limit=-6.13319, soft_upper_limit=6.13319, k_position=20`) and UR5e `max_effort=150.0 Nm` (`ur_description/config/ur5e/joint_limits.yaml`). Notice `-1.4596 rad` is far inside position limits; clamping occurs solely because gravitational + deceleration torque on `shoulder_lift_joint` (carrying the arm plus the `0.45 kg` simulated gripper adapter) momentarily reaches the `150.0 Nm` effort limit, causing `gz_ros2_control::JointSoftLimiter` to adjust the position command by `~0.0032 rad`. All `20/20` trajectories nevertheless completed with `Goal reached, success!` and `<= 0.006448 rad` elbow tracking error.

---

## 4. Live Scenario Results (`task-743`)

| Scenario | Terminal State | State Transition Sequence | Final Gripper Telemetry | MoveIt / Controller Result |
| --- | --- | --- | --- | --- |
| **Cycle 1 (`auto_start=true`)** | `COMPLETED` | `HOME -> DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE -> CHECK_REACHABILITY -> MOVE_TO_PRE_GRASP -> MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> LIFT_OBJECT -> MOVE_TO_PLACE -> OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME -> COMPLETED` | `state=IDLE, gripper_closed=0, part_gripped=0, fault=0, gripping_force=50, cycle_counter=1, mqtt_connected=True` | Planned & executed cleanly (`Goal reached, success!`); no `PLACE_APPROACH` failures |
| **Cycle 2 (`START` trigger)** | `COMPLETED` | `HOME -> HOME -> DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE -> CHECK_REACHABILITY -> MOVE_TO_PRE_GRASP -> MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> LIFT_OBJECT -> MOVE_TO_PLACE -> OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME -> COMPLETED` | `state=IDLE, gripper_closed=0, part_gripped=0, fault=0, gripping_force=50, cycle_counter=2, mqtt_connected=True` | Planned & executed cleanly after `self._core.reset()` |
| **Cycle 3 (`sim_object_present=false`)** | `ABORTED` | `HOME -> HOME -> DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE -> CHECK_REACHABILITY -> MOVE_TO_PRE_GRASP -> MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> RETRY_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> RETREAT -> ABORTED` | `state=IDLE, gripper_closed=0, part_gripped=0, fault=0, gripping_force=50, cycle_counter=4, mqtt_connected=True` | Retried once, retreated, aborted safely without entering `LIFT_OBJECT` or `MOVE_TO_PLACE` |

### `elbow_joint` Tracking During `MOVE_TO_PLACE`
Subscribed to `/joint_trajectory_controller/controller_state` (`feedback.positions`, `reference.positions`, `error.positions`):
- **Cycle 1 (`2068` samples)**:
  - First: `actual=1.646532`, `ref=1.646499`, `err=-0.000033 rad`
  - Mid: `actual=1.750106`, `ref=1.751165`, `err=0.001060 rad`
  - Last: `actual=2.001132`, `ref=2.001165`, `err=0.000033 rad`
  - Worst (`MAX_ABS_ERR_RAD`): **`0.006448 rad`** at `(actual=1.883528, ref=1.889977)` (vs `0.200000 rad` allowed)
- **Cycle 2 (`2044` samples)**:
  - First: `actual=1.649552`, `ref=1.649508`, `err=-0.000044 rad`
  - Mid: `actual=1.748561`, `ref=1.749527`, `err=0.000966 rad`
  - Last: `actual=1.983427`, `ref=1.983496`, `err=0.000069 rad`
  - Worst (`MAX_ABS_ERR_RAD`): **`0.006078 rad`** at `(actual=1.880610, ref=1.886689)` (vs `0.200000 rad` allowed)
