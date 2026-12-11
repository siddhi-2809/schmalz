# Dependency Compatibility Report — ROS 2 Lyrical Luth

## 1. Platform & Base Image Alignment

| Component | Target Version / Image | Notes & Compatibility |
|---|---|---|
| Host Container OS | Ubuntu 26.04 LTS (`Resolute Raccoon`) | Tier-1 supported OS for ROS 2 Lyrical Luth. |
| ROS 2 Distribution | ROS 2 Lyrical Luth (`lyrical`, May 2026 LTS) | Base container image: `osrf/ros:lyrical-desktop`. |
| Gazebo Simulator | Gazebo Jetty (`ros_gz` / `gz-sim`) | Official Gazebo pairing for ROS 2 Lyrical Luth. |
| MQTT Broker | Eclipse Mosquitto 2.x (`eclipse-mosquitto:2`) | Separate Compose service on internal Docker network; requires explicit `listener 1883` and `allow_anonymous true` in `mosquitto.conf` (breaking change since Mosquitto 2.0). |

## 2. Core ROS 2 & Simulation Dependencies

| Package / Dependency | Source | Why It Is Needed | ROS 2 Lyrical Compatibility & Notes |
|---|---|---|---|
| `rclpy` | `osrf/ros:lyrical-desktop` | Python client library for all three ROS 2 nodes (`vision_publisher_node`, `gripper_iodd_node`, `pick_place_node`). | Native core package in Lyrical. |
| `ur_simulation_gz` | `ros-lyrical-ur-simulation-gz` (apt) or `Universal_Robots_ROS2_GZ_Simulation` (`ur_simulation_gz.lyrical.repos`) | Genuine UR5e physics simulation in Gazebo (`ur_sim_control.launch.py`, `ur_sim_moveit.launch.py`). | Upstream repo provides `ur_simulation_gz.lyrical.repos` targeting `rolling`/`main`/`ros2` branches for Lyrical. If a given apt mirror lacks the binary deb, overlay-build from `ur_simulation_gz.lyrical.repos`. |
| `ur_description` | `ros-lyrical-ur-description` | UR5e URDF/Xacro kinematic, visual, and collision models. | Lyrical schema expects updated `visual_parameters.yaml` / absolute config paths in launch overrides. |
| `ur_moveit_config` | `ros-lyrical-ur-moveit-config` | SRDF semantic model, kinematics (`kinematics.yaml`), and MoveIt controller mappings for UR5e. | Compatible with `ur_simulation_gz` via `ur_type:=ur5e`. |
| `moveit` & `moveit_msgs` | `ros-lyrical-moveit`, `ros-lyrical-moveit-msgs` | Motion planning (`move_group` server) and action/service interfaces (`MoveGroup`, `ExecuteTrajectory`, `GetPositionIK`, `ApplyPlanningScene`). | Using `moveit_msgs` action/service clients in `rclpy` avoids embedding a second `moveit_cpp` instance alongside `ur_sim_moveit.launch.py`'s `move_group` node. |
| `ros_gz` & `gz_ros2_control` | `ros-lyrical-ros-gz`, `ros-lyrical-gz-ros2-control` | Bridges Gazebo Jetty simulation time (`/clock`), entities, and `ros2_control` hardware interfaces. | Official Lyrical / Gazebo Jetty integration stack. |
| `controller_manager` & `joint_trajectory_controller` | `ros-lyrical-controller-manager`, `ros-lyrical-joint-trajectory-controller` | Executes planned UR5e joint trajectories in Gazebo `ros2_control`. | In ROS 2 Lyrical UR tooling, upstream `joint_trajectory_controller` is used natively instead of legacy scaled trajectory controller workarounds. |
| `tf2_ros` & `tf2_geometry_msgs` | `ros-lyrical-tf2-ros`, `ros-lyrical-tf2-geometry-msgs` | Transforms simulated camera-frame object poses into the robot base frame (`base_link` / `world`) using `Buffer`, `TransformListener`, and `buffer.transform()`. | Native Lyrical packages; `tf2_geometry_msgs` registers `PoseStamped` transform support in Python. |
| `vision_msgs` | `ros-lyrical-vision-msgs` | Standard 3D detection message definitions (`Detection3DArray`, `Detection3D`, `ObjectHypothesisWithPose`) published by `vision_publisher_node`. | Native ROS 2 Lyrical apt package (`ros-lyrical-vision-msgs`). |

## 3. Additional Python & System Dependencies (Documented Rationale)

| Dependency | Package | Why It Is Needed | Compatibility / Risk Mitigation |
|---|---|---|---|
| `paho-mqtt` | `python3-paho-mqtt` (Ubuntu apt) | MQTT client for `gripper_iodd_node` (and any MQTT telemetry/control bridge) to communicate with the Mosquitto broker. | Installed via `apt` (`python3-paho-mqtt`) instead of `pip` to respect Ubuntu 26.04 PEP 668 externally managed Python environments. Note: `paho-mqtt` 2.x requires `mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, ...)` in callbacks. |
| `defusedxml` | `python3-defusedxml` (Ubuntu apt) | Safe XML parsing of `TwoGrip-TG200-IODD1.1.xml` (protects against XML entity expansion / DTD attacks while preserving standard `ElementTree` API). | Pure Python; installed via `apt` (`python3-defusedxml`). |
| `mosquitto-clients` | `mosquitto-clients` (Ubuntu apt) | CLI tools (`mosquitto_pub`, `mosquitto_sub`) for container healthchecks and MQTT debugging/verification. | Lightweight standard Ubuntu package. |
| `pytest` | `python3-pytest` (Ubuntu apt) | Runs automated unit and integration tests for IODD parsing, TF2 math, MQTT state handling, and retry logic. | Standard ROS 2 `ament_python` test runner dependency. |
| `colcon`, `rosdep`, `vcstool`, `git` | `python3-colcon-common-extensions`, `python3-rosdep`, `python3-vcstool`, `git` | Building the ROS 2 workspace and optionally fetching source overlays if any upstream Lyrical deb lags. | Standard ROS 2 build toolchain. |

## 4. Known Risks & Current Verification Status

1. **Docker Build / Runtime Not Yet Executed Here:**
   - The Docker environment (`docker/Dockerfile`, `docker-compose.yml`) and package skeleton have been created and checked for structure, but `docker compose up --build` has **not yet been executed** in this environment (the local Docker daemon pipe was not accessible from the sandboxed terminal).
   - Once built on a host with Docker running, verify `apt-cache policy ros-lyrical-ur-simulation-gz` succeeds against the OSRF apt repository; if any package is temporarily absent from the binary sync, switch that package to source checkout using `Universal_Robots_ROS2_GZ_Simulation`'s `ur_simulation_gz.lyrical.repos`.
2. **Missing Required Input File (`TwoGrip-TG200-IODD1.1.xml`):**
   - Inspection of `c:\Users\siddh\OneDrive\Desktop\sclazcam` showed an empty directory; `TwoGrip-TG200-IODD1.1.xml` is **not present**.
   - Per project rules ("Do not invent IODD bit offsets, parameter indexes or subindices. Parse the actual XML dynamically."), `TwoGrip-TG200-IODD1.1.xml` must be provided and placed in `ros2_ws/src/ur5e_pick_place/config/iodd/TwoGrip-TG200-IODD1.1.xml` before implementing and testing `gripper_iodd_node`.
