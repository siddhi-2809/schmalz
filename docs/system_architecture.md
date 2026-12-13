# System Architecture — UR5e Pick-and-Place (ROS 2 Lyrical Luth)

## Overview

The system implements a containerized, modular ROS 2 Lyrical Luth pick-and-place pipeline for a simulated Universal Robots UR5e arm running in Gazebo Jetty (`ur_simulation_gz`) with MoveIt 2 motion planning, TF2 coordinate transforms, simulated 3D vision detections, and Mosquitto MQTT communication for an IODD-configured two-finger gripper.

## Architecture Diagram

```text
+-----------------------------------------------------------------------------------+
| Single Container: `ur5e_pick_place_app` (`schmalz-ros2_app:latest`)                |
|                                                                                   |
|  +---------------------------+    MQTT (127.0.0.1:1883)       +----------------+  |
|  |  Mosquitto Broker (2.0.22)| <----------------------------> | gripper_iodd_  |  |
|  |  Supervised by entrypoint |  twogrip/process_data/out      | node (rclpy)   |  |
|  +---------------------------+  twogrip/process_data/in       |                |  |
|                                 twogrip/param/read|write/*    | - iodd_parser  |  |
|                                 twogrip/command, status       | - gripper_core |  |
|                                                               +-------+--------+  |
|                                                                       ^           |
|                                                 /gripper/command      |           |
|                                                 /gripper/state        |           |
|                                                                       v           |
|  +---------------------------+   /vision/detections           +-------+--------+  |
|  | vision_publisher_node     | -----------------------------> | pick_place_    |  |
|  | (rclpy)                   |   /vision/detection_status     | node (rclpy)   |  |
|  | - vision_core             |                                |                |  |
|  +-------------+-------------+                                | - 15-step FSM  |  |
|                |                                              | - TF2 lookup   |  |
|                | TF2 (camera_color_optical_frame -> base_link)| - Retry/Safety |  |
|                v                                              +-------+--------+  |
|  +---------------------------+                                        |           |
|  | TF2 / robot_state_pub     | <--------------------------------------+           |
|  | world -> base_link ->     |   /compute_ik, /apply_planning_scene,              |
|  | tool0 -> gripper_tcp      |   /move_action (MoveGroup)                         |
|  | base_link -> camera_*     |                                        |           |
|  +---------------------------+                                        v           |
|                                                         +-------------+--------+  |
|                                                         | MoveIt 2 (move_group) |  |
|                                                         +-------------+--------+  |
|                                                                       |           |
|                                            /joint_trajectory_controller           |
|                                            /follow_joint_trajectory               |
|                                                                       v           |
|                                                         +-------------+--------+  |
|                                                         | Gazebo Jetty +       |  |
|                                                         | gz_ros2_control (UR5e)|  |
|                                                         +----------------------+  |
+-----------------------------------------------------------------------------------+
```

## ROS 2 Nodes

1. **`vision_publisher_node`** (`ur5e_pick_place/vision/vision_publisher_node.py`, core in `vision_core.py`)
   - Publishes simulated camera-frame 3D detections (`/vision/detections`), TF2-transformed valid candidate poses (`/vision/candidate_pose`, `/vision/candidate_poses`), JSON diagnostic status (`/vision/detection_status`), and RViz markers (`/vision/markers`).
   - Supports dynamic scenario switching (`all`, `valid`, `low_confidence`, `invalid`, `out_of_workspace`) and live `confidence_threshold` updates.
2. **`gripper_iodd_node`** (`ur5e_pick_place/gripper/gripper_iodd_node.py`, core in `iodd_parser.py` and `gripper_core.py`)
   - Securely parses IODD 1.1 XML via `defusedxml.ElementTree` at startup (`TwoGrip-TG200-IODD1.1.xml` when provided).
   - Refuses hardware-specific IODD operation when the XML is missing unless `simulation_mode:=true` is explicitly enabled (which activates the labeled simulation adapter).
   - Runs the `IDLE -> OPENING -> CLOSING -> CLOSED | GRIP_VERIFIED | ERROR | DISCONNECTED` state machine with actuator settling delays, read/write permission enforcement (`GrippingForce` index 64 `rw`, `CycleCounter` index 65 `ro`), and Mosquitto MQTT cyclic/acyclic topics.
3. **`pick_place_node`** (`ur5e_pick_place/pick_place/pick_place_node.py`, core in `pick_place_core.py`)
   - Executes the 15-step sequence: `HOME -> DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE -> CHECK_REACHABILITY -> MOVE_TO_PRE_GRASP -> MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> LIFT_OBJECT -> MOVE_TO_PLACE -> OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME -> COMPLETED`.
   - Uses TF2 for camera-to-base transforms, MoveIt 2 `/compute_ik` + `/apply_planning_scene` + `/move_action` (`MoveGroup`) for collision-aware planning and execution, and enforces grip verification with `RETRY_GRASP` / safe abort on empty grasps (`GripperClosed=1, PartGripped=0`) or MQTT broker disconnects.
4. **`web_ui_node`** (`ur5e_pick_place/web_ui/web_ui_node.py`, core in `web_ui_core.py`)
   - Serves the offline HTTP/SSE HMI dashboard (`127.0.0.1:8080`) with live gripper LEDs, `CycleCounter`, `ProcessDataOut` hex frame, 15-step pipeline stepper, SVG workcell + joint telemetry, vision filters, missed-grasp toggle, dynamic drop target config, MQTT RPC tests, and E-Stop.
5. **`console_monitor_node`** (`ur5e_pick_place/console/console_monitor_node.py`, core in `console_formatter.py`)
   - Observes live `/clock`, `/joint_states`, `/vision/detection_status`, `/gripper/state`, `/pick_place/state`, and MQTT `twogrip/status` to render clean `[OK]` / `[INFO]` / `[WARNING]` / `[ERROR]` / `[SUCCESS]` terminal status (`LOG_MODE=NORMAL`) while preserving full ROS 2 / Gazebo / MoveIt logs in `/tmp/ur5e_system.log` (`LOG_MODE=DEBUG` streams full verbose logs).

## Coordinate Frames & TF Tree

- `world` -> `base_link` (`xyz=(0, 0, 0)`, `rpy=(0, 0, 0)`)
- `base_link` -> `base` (`q=(0, 0, 1, 0)` — $180^\circ$ yaw difference in `ur_description`; all planning and vision validation use `base_link`, never assuming `base == base_link`)
- `base_link` -> `camera_link` -> `camera_color_optical_frame` (`xyz=(0.50, 0.00, 1.10)`, $R_x(\pi)$, `q=(1, 0, 0, 0)`)
- `base_link` -> `...` -> `tool0` -> `gripper_base_link` -> `gripper_tcp` (`xyz=(0, 0, 0.14)` along `tool0` $+Z$)
- Top-down `tool0` grasp orientation in `base_link`: `q=(-0.70710678, 0.70710678, 0.0, 0.0)` (verified via `/compute_fk` on the UR5e elbow-up `HOME` configuration).
