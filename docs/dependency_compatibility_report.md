# Dependency Compatibility Report — ROS 2 Lyrical Luth

## 1. Platform & Base Image Alignment

| Component | Target Version / Image | Verified Status | Notes & Findings |
|---|---|---|---|
| Container OS | Ubuntu 26.04 LTS (`Resolute Raccoon`) | Verified in Docker build | Tier-1 platform for ROS 2 Lyrical Luth. |
| ROS 2 Distribution | ROS 2 Lyrical Luth (`lyrical`) | Verified in Docker build & `colcon test` | Base image: `osrf/ros:lyrical-desktop`. |
| Gazebo Simulator | Gazebo Sim `10.7.0` (Jetty) | Verified live in container | Launched headless (`-s -r`) via `ur_simulation_gz`. |
| MQTT Broker | Eclipse Mosquitto (`2.0.22`, apt package) | Verified live inside single container | Runs inside `ur5e_pick_place_app` on `127.0.0.1:1883` (`allow_anonymous true`, `persistence false`, `/tmp/mosquitto.log`). |

## 2. Core ROS 2 & Simulation Dependencies

| Package / Dependency | Source | Why It Is Needed | Lyrical Compatibility Findings |
|---|---|---|---|
| `rclpy` | `osrf/ros:lyrical-desktop` | Python client library for all three nodes. | Runs on Python `3.14.4` in Ubuntu 26.04. Added `RuntimeError` shutdown guard for `SIGINT` race during `take_message` teardown. |
| `ur_simulation_gz` | `ros-lyrical-ur-simulation-gz` (`3.0.0-1resolute`) | Genuine UR5e Gazebo simulation (`ur_sim_control.launch.py`). | Installs cleanly from `packages.ros.org`. Uses `joint_trajectory_controller` natively. |
| `ur_description` | `ros-lyrical-ur-description` | UR5e kinematic/visual/collision Xacro (`ur_macro.xacro`). | `base_link` and `base` differ by $180^\circ$ yaw (`q=(0,0,1,0)`); `tool0` downward orientation at `HOME` is `q=(-0.70710678, 0.70710678, 0, 0)`. |
| `ur_moveit_config` | `ros-lyrical-ur-moveit-config` (`6.3.1-1resolute`) | SRDF (`ur_manipulator` group), kinematics, OMPL, and `ur_moveit.launch.py`. | **Critical finding:** `ur_moveit.launch.py` invokes `ur_robot_driver/wait_for_robot_description`, which is not pulled as an apt dependency of `ur_moveit_config`—explicitly added `ros-lyrical-ur-robot-driver`. |
| `ur_robot_driver` | `ros-lyrical-ur-robot-driver` (`6.3.1-1resolute`) | Provides `wait_for_robot_description` required by `ur_moveit.launch.py`. | Verified in container launch. |
| `moveit` & `moveit_msgs` | `ros-lyrical-moveit`, `ros-lyrical-moveit-msgs` (`2.15.2`) | `move_group` server, `/compute_ik`, `/compute_fk`, `/apply_planning_scene`, `/move_action`. | Tested live with OMPL `RRTConnect` and Gazebo `joint_trajectory_controller`. |
| `ros_gz` & `gz_ros2_control` | `ros-lyrical-ros-gz` (`3.0.12`), `ros-lyrical-gz-ros2-control` (`3.0.9`) | Bridges `/clock` and Gazebo `ros2_control` hardware interfaces. | Verified `joint_state_broadcaster` and `joint_trajectory_controller` active. |
| `ros2controlcli` | `ros-lyrical-ros2controlcli` (`6.14.0`) | Provides `ros2 control list_controllers` CLI verification. | Installed explicitly in `Dockerfile`. |
| `tf2_ros` & `tf2_geometry_msgs` | `ros-lyrical-tf2-ros`, `ros-lyrical-tf2-geometry-msgs` | Camera-to-base transforms (`Buffer`, `TransformListener`). | Verified in unit/ROS tests and live Gazebo TF tree. |
| `vision_msgs` | `ros-lyrical-vision-msgs` | `Detection3DArray`, `Detection3D`, `ObjectHypothesisWithPose`. | **Critical finding:** `apt-get upgrade -y` is required in `Dockerfile` before installing `ros-lyrical-vision-msgs` so `ros-lyrical-std-msgs` shares the same `rosidl_typesupport_fastrtps_c` ABI (`has_buffer_fields_std_msgs__msg__Header`). |
| `sensor_msgs`, `shape_msgs`, `control_msgs`, `visualization_msgs` | Base / MoveIt deps | `JointState`, `SolidPrimitive` (MoveIt table collision), `FollowJointTrajectory` probe, RViz markers. | Declared in `package.xml`. |

## 3. Additional Python & System Dependencies

| Dependency | Package | Why It Is Needed | Compatibility Findings |
|---|---|---|---|
| `paho-mqtt` | `python3-paho-mqtt` (apt) | Mosquitto MQTT client in `gripper_iodd_node`. | Uses `paho-mqtt` 2.x `CallbackAPIVersion.VERSION2`; installed via `apt` to respect Ubuntu 26.04 PEP 668. |
| `defusedxml` | `python3-defusedxml` (apt) | Secure XML parsing of IODD 1.1 files without DTD/XXE exposure. | Installed via `apt`. |
| `pytest` | `python3-pytest` (apt) | `colcon test` / `pytest` runner. | **Critical finding:** Ubuntu 26.04 `setuptools` removed `tests_require`; `setup.py` must use `extras_require={'test': ['pytest']}` for `colcon test` to discover `pytest` tests. |
| `mosquitto`, `mosquitto-clients` | Ubuntu apt | In-container MQTT broker + readiness/CLI tools. | Installed in `Dockerfile`; supervised in `entrypoint.sh` (`127.0.0.1:1883`). |
| `xacro`, `robot_state_publisher` | Base / UR deps | Expands `ur5e_workcell.urdf.xacro` and publishes `/tf` + `/robot_description`. | Verified live. |
