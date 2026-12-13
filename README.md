# UR5e Pick-and-Place Application (ROS 2 Lyrical Luth)

![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical_Luth-22314E)
![Gazebo](https://img.shields.io/badge/Gazebo_Sim-10.7.0_Jetty-FF6600)
![MoveIt 2](https://img.shields.io/badge/MoveIt_2-UR5e-0EA5E9)
![MQTT](https://img.shields.io/badge/MQTT-Eclipse_Mosquitto-3C5280)
![Python](https://img.shields.io/badge/Python-rclpy-3776AB)

A containerized **ROS 2 Lyrical Luth** (`rclpy`) pick-and-place application for a simulated **Universal Robots UR5e** robotic arm using **Gazebo Sim**, **MoveIt 2**, **TF2** coordinate transforms, a simulated 3D vision pipeline, **Eclipse Mosquitto** MQTT communication, dynamic **IODD 1.1 XML** gripper parameter/process-data handling, an industrial terminal status monitor, and an offline **Web HMI Dashboard**.

---

## 1. Project Overview

This repository connects perception, motion planning, gripper I/O, and live monitoring inside **one single Docker container** (`ur5e_pick_place_app`):

- A simulated overhead camera publishes 3D object detections and transforms valid poses from the camera optical frame into the robot base frame (`base_link`).
- A dynamic IODD XML parser and Mosquitto MQTT bridge manage cyclic gripper commands/status (`ProcessDataOut` / `ProcessDataIn`) and acyclic parameters (`GrippingForce` index `64` read/write, `CycleCounter` index `65` read-only) with actuator settling delays and edge-case checks.
- A MoveIt 2 pick-and-place controller plans collision-aware trajectories for the simulated UR5e robot in Gazebo and automatically retries or safely aborts on missed grasps without carrying an empty gripper to the drop zone.
- A clean console HMI monitor and a lightweight HTTP/Server-Sent Events (SSE) Web Dashboard expose live telemetry and edge-case testing controls.

> **Vendor IODD Notice:** The original `TwoGrip-TG200-IODD1.1.xml` file was not provided in the starter archive. When absent, `gripper_iodd_node` in simulation mode (`simulation_mode:=true`) dynamically parses `ros2_ws/src/ur5e_pick_place/test/fixtures/synthetic_iodd_fixture.xml` as a labeled **simulation fallback** (`iodd_source: "synthetic_fixture"`, `mode: "simulation_adapter"`). It is **not** original vendor hardware data. In strict mode (`simulation_mode:=false`), missing vendor XML puts the node safely into `ERROR`.

---

## 2. Key Features

- **Single-Command Execution:** Starts Mosquitto, Gazebo Sim (Jetty), MoveIt 2, `ros2_control`, and all 5 ROS 2 Python nodes in one container via `docker compose up --build`.
- **Simulated 3D Vision & Filtering:** Publishes `vision_msgs/Detection3DArray`, transforms candidates into `base_link` via `tf2_ros`, and filters out invalid flags, non-unit/NaN quaternions, low-confidence detections, and out-of-workspace targets.
- **Dynamic IODD 1.1 Parsing (`defusedxml`):** Extracts `ProcessDataIn` / `ProcessDataOut` bit offsets and `VariableCollection` parameters dynamically at startup without hardcoded offsets.
- **MQTT Bridge & Edge-Case Handling:** Supports cyclic hex process data packing/unpacking, read-only parameter write rejection (`CycleCounter` index `65`), conflicting simultaneous `OPEN` + `CLOSE` rejection, non-blocking settling delays, and broker disconnect recovery.
- **Genuine UR5e Simulation + MoveIt 2:** Plans and executes collision-checked trajectories (`ur_simulation_gz` + `ur_moveit_config` + `joint_trajectory_controller`).
- **Missed-Grasp Retry & Safe Abort:** If `GripperClosed == 1` and `PartGripped == 0`, aborts lift, reopens the gripper, logs the failure, retries up to `max_grasp_retries`, and safely aborts (`ABORTED`) without moving an empty gripper to the place zone if retries are exhausted. Works for arbitrary detected pick poses and configurable drop coordinates.
- **Clean Terminal HMI (`NORMAL` vs `DEBUG`) & Web Dashboard:** Human-readable status lines by default (`LOG_MODE=NORMAL`), raw verbose logs on demand (`LOG_MODE=DEBUG`), full detailed logs preserved at `/tmp/ur5e_system.log`, plus a live Web UI at `http://127.0.0.1:8080`.
- **Clean `Ctrl + C` Shutdown:** Forwards `SIGINT`/`SIGTERM` cleanly to ROS 2, Gazebo, MoveIt 2, and Mosquitto without leaving hanging processes.

---

## 3. System Architecture

All components run inside a single container (`ur5e_pick_place_app`), supervised by `docker/entrypoint.sh`:

```text
+---------------------------------------------------------------------------------+
| Single Container: ur5e_pick_place_app (ROS 2 Lyrical + Gazebo + MoveIt + MQTT)  |
|                                                                                 |
|  [Mosquitto Broker :1883] <----MQTT----> [gripper_iodd_node]                    |
|           ^                                     ^                               |
|           | MQTT (status/param/PD_OUT)          | /gripper/command, /state      |
|           v                                     v                               |
|  [web_ui_node :8080]   <---ROS Topics---> [pick_place_node] <--- /vision/* ---  |
|  [console_monitor_node]                         |            [vision_publisher] |
|                                                 |                               |
|                              /compute_ik, /move_action, /apply_planning_scene   |
|                                                 v                               |
|                     [MoveIt 2 move_group] ---> [Gazebo Sim UR5e + Controllers]  |
+---------------------------------------------------------------------------------+
```

### ROS 2 Python Nodes (`rclpy`)

| Node Name | Module Path | Launch Timing | Role |
|---|---|---|---|
| `vision_publisher_node` | `ur5e_pick_place/vision/` | `t = 4.0 s` | Publishes simulated detections, TF2-transformed poses in `base_link`, status JSON, and RViz markers. |
| `gripper_iodd_node` | `ur5e_pick_place/gripper/` | `t = 4.0 s` | Parses IODD XML with `defusedxml`, runs the gripper state machine, enforces `rw`/`ro` permissions, and bridges Mosquitto MQTT. |
| `pick_place_node` | `ur5e_pick_place/pick_place/` | `t = 4.0 s` | Validates targets, checks TF2 and MoveIt 2 IK/collisions, drives trajectories, verifies grip, and handles retries/aborts. |
| `web_ui_node` | `ur5e_pick_place/web_ui/` | Immediate (`t = 0 s`) | Serves the offline HTML/CSS/JS + SSE Web Dashboard on `0.0.0.0:8080` and bridges UI actions to ROS 2 / MQTT. |
| `console_monitor_node` | `ur5e_pick_place/console/` | Immediate (`t = 0 s`) | Observes live `/clock`, `/joint_states`, `/vision/detection_status`, `/gripper/state`, `/pick_place/state`, and MQTT status to render clean terminal output. |

### How Components Communicate

1. **`vision_publisher_node` -> `pick_place_node`:** Publishes raw camera-frame `vision_msgs/Detection3DArray` (`/vision/detections` in `camera_color_optical_frame`) and filtering metadata (`/vision/detection_status`). `pick_place_node` validates metadata, transforms poses to `base_link` via TF2, and verifies reachability with MoveIt 2 (`/compute_ik`).
2. **`pick_place_node` <-> `gripper_iodd_node` <-> Mosquitto:** `pick_place_node` issues `OPEN` / `CLOSE` commands via `/gripper/command` and monitors `/gripper/state`. `gripper_iodd_node` translates commands into cyclic MQTT `ProcessDataOut` (`twogrip/process_data/out`) and updates `ProcessDataIn` (`twogrip/process_data/in`) after actuator settling delays.
3. **`web_ui_node` & `console_monitor_node`:** Both subscribe passively to ROS 2 telemetry and Mosquitto (`127.0.0.1:1883`). `web_ui_node` also exposes REST POST actions for triggering cycles, toggling simulated part presence, updating vision/drop parameters, testing acyclic MQTT parameter RPCs, and Emergency Stop.

---

## 4. Technology Stack

| Layer | Technology |
|---|---|
| **OS & Container** | Ubuntu 26.04 (`Resolute Raccoon`), Docker, Docker Compose (`osrf/ros:lyrical-desktop`) |
| **ROS Distribution** | ROS 2 **Lyrical Luth** (`ROS_DISTRO=lyrical`), Python (`rclpy`), `tf2_ros`, `tf2_geometry_msgs`, `vision_msgs`, `moveit_msgs` |
| **Robot & Physics** | Universal Robots **UR5e**, Gazebo Sim `10.7.0` (`ur_simulation_gz`), `gz_ros2_control`, `joint_trajectory_controller`, `joint_state_broadcaster`, `ur_robot_driver` (`6.3.1`) |
| **Motion Planning** | MoveIt 2 (`move_group`, OMPL `RRTConnect`, KDL kinematics, `/apply_planning_scene`) |
| **MQTT & IODD** | Eclipse Mosquitto (`2.0.22`), `python3-paho-mqtt` (`2.1.0`), `python3-defusedxml` (`0.7.1`) |
| **Web Dashboard** | Python standard library (`ThreadingHTTPServer`), Server-Sent Events (`/api/events`), plain HTML5 / CSS3 / JavaScript (no external CDNs) |
| **Testing** | Python `unittest`, `pytest` (`colcon test`), live ROS 2 + Mosquitto integration suites |

---

## 5. Project Directory Structure

```text
schmalz/
├── .dockerignore
├── .gitattributes
├── .gitignore
├── README.md
├── docker-compose.yml                  # Single-container headless stack (Mosquitto + ROS 2 + Gazebo + MoveIt + Web UI)
├── docker-compose.gui.yml              # Optional X11/WSLg override for Gazebo GUI + RViz2
├── git_commit_history.txt              # Exported local Git commit history
├── git_push_history.txt                # Template/record for actual GitHub push history
├── docker/
│   ├── Dockerfile                      # ROS 2 Lyrical + UR5e Gazebo + MoveIt 2 + Mosquitto image
│   └── entrypoint.sh                   # Broker readiness check, NORMAL/DEBUG log streaming, clean SIGINT teardown
├── mosquitto/
│   └── config/
│       └── mosquitto.conf              # In-container localhost Mosquitto configuration (port 1883)
├── docs/
│   ├── dependency_compatibility_report.md
│   ├── final_requirements_audit.md
│   ├── live_simulation_verification_report.md
│   ├── mqtt_protocol.md
│   ├── system_architecture.md
│   └── testing_report.md
└── ros2_ws/
    └── src/
        └── ur5e_pick_place/
            ├── package.xml
            ├── setup.cfg
            ├── setup.py
            ├── resource/ur5e_pick_place
            ├── config/
            │   ├── gripper_params.yaml
            │   ├── pick_place_params.yaml
            │   ├── vision_params.yaml
            │   └── iodd/README.md      # Drop TwoGrip-TG200-IODD1.1.xml here when available
            ├── launch/
            │   ├── pick_place.launch.py
            │   └── vision.launch.py
            ├── urdf/
            │   └── ur5e_workcell.urdf.xacro
            ├── worlds/
            │   └── pick_place_workcell.sdf
            ├── web_ui/                 # Static HTML, CSS, JS assets for dashboard
            │   ├── app.js
            │   ├── index.html
            │   └── style.css
            ├── ur5e_pick_place/        # ROS 2 Python package modules
            │   ├── __init__.py
            │   ├── console/
            │   │   ├── __init__.py
            │   │   ├── console_formatter.py
            │   │   └── console_monitor_node.py
            │   ├── gripper/
            │   │   ├── __init__.py
            │   │   ├── gripper_core.py
            │   │   ├── gripper_iodd_node.py
            │   │   └── iodd_parser.py
            │   ├── pick_place/
            │   │   ├── __init__.py
            │   │   ├── pick_place_core.py
            │   │   └── pick_place_node.py
            │   ├── vision/
            │   │   ├── __init__.py
            │   │   ├── vision_core.py
            │   │   └── vision_publisher_node.py
            │   └── web_ui/
            │       ├── __init__.py
            │       ├── web_ui_core.py
            │       └── web_ui_node.py
            └── test/
                ├── fixtures/synthetic_iodd_fixture.xml
                ├── test_console_formatter.py
                ├── test_gripper_core.py
                ├── test_gripper_node_ros.py
                ├── test_iodd_parser.py
                ├── test_pick_place_core.py
                ├── test_pick_place_node_ros.py
                ├── test_vision_core.py
                ├── test_vision_node_ros.py
                ├── test_web_ui.py
                └── test_workcell_assets.py
```

---

## 6. Prerequisites

- **Docker Engine** and **Docker Compose v2** (`docker compose`)
- On Windows: **Docker Desktop** with WSL2 backend enabled
- Python 3.10+ on the host (only needed if running pure-Python unit tests outside Docker)
- ~10+ GB free disk space for the `osrf/ros:lyrical-desktop` container image

---

## 7. Installation and Setup

### Clone the repository

```bash
git clone <https://github.com/siddhi-2809/schmalz.git>
cd schmalz
```

> **Windows OneDrive Tip:** If cloning onto a OneDrive-synced folder on Windows, ensure files are locally hydrated (not cloud placeholders) before building with Docker, or clone into a standard local directory (such as `~/projects/schmalz`).

---

## 8. Docker Build and Run Commands

### Build

```bash
docker compose build
```

### Run

```bash
docker compose up
```

### Run with rebuild

```bash
docker compose up --build
```

### Stop

Press:
```bash
Ctrl + C
```
Or, if running in detached background mode (`docker compose up -d`), run:
```bash
docker compose down
```

### Optional Modes

- **Optional GUI Mode (Linux / WSLg X11 hosts for Gazebo GUI + RViz2):**
  ```bash
  docker compose -f docker-compose.yml -f docker-compose.gui.yml up --build
  ```
- **Standalone Vision Node Only:**
  ```bash
  docker compose run --rm ros2_app ros2 launch ur5e_pick_place vision.launch.py scenario:=all
  ```

---

## 9. Web Dashboard

Once `docker compose up` starts `web_ui_node`, open the industrial HMI dashboard in your browser:

**[http://127.0.0.1:8080](http://127.0.0.1:8080)**

*(Using `127.0.0.1:8080` is recommended on Windows because `docker-compose.yml` maps IPv4 `127.0.0.1:8080:8080`, avoiding IPv6 `::1` localhost lookup delays. `http://localhost:8080` also works on hosts resolving IPv4 loopback.)*

### Implemented Dashboard Features

- **Top Status Bar & Quick Actions:** Live pills for SSE link status, MQTT link status (`127.0.0.1:1883`), active IODD source (`synthetic_fixture` / `vendor_iodd` / `none`), active pick-and-place state, **Run Cycle (START)**, and **E-STOP**.
- **Pipeline Stepper:** Real-time step progress across the active pick-and-place states, displaying object ID, grasp attempt number, and transition reason.
- **IODD Gripper & MQTT Panel:**
  - KPI readouts for `CycleCounter` (index `65.0`, `ro`) and `GrippingForce` (index `64.0`, `rw`).
  - Live LED indicators for `GripperClosed`, `PartGripped`, `Fault`, `OpenCmd`, `CloseCmd`, and `MQTT Link`.
  - Packed `ProcessDataOut` hexadecimal frame (`process_data_out_hex`) and bit count, plus mode (`simulation_adapter` / hardware) and IODD source.
  - Manual **OPEN / CLOSE / RESET**, **Test Conflict** (simultaneous `open_cmd: true` + `close_cmd: true`), **Simulated Part Present ON/OFF** (`/api/gripper/sim_part`), and live **Acyclic IODD MQTT RPC** buttons (`Write Force (64)`, `Read 64`, `Test RO Write (65)`).
- **2D Workcell SVG & UR5e Joint Telemetry:** Overhead `base_link` map showing the UR5e base, workspace ring, workbench, drop zone, detected objects, live TF2 `gripper_tcp` position, and all 6 UR5e joint angles (`/joint_states`).
- **Vision Filter & Dynamic Drop Configuration:** Live table of detections (`object_id`, `confidence`, `validity_status`, transformed `base_link` pose), runtime `scenario` & `confidence_threshold` controls, and dynamic drop coordinates `(x, y, z)` + `max_grasp_retries`.
- **Live Audit Log (`/api/events`):** Real-time event stream pushed over Server-Sent Events.

---

## 10. Pick-and-Place Workflow

The state machine in `PickPlaceControllerCore` (`ur5e_pick_place/pick_place/pick_place_core.py`) defines **19 total enum states** in `PickPlaceState`: **16 sequential nominal stages** (15 active steps + terminal `COMPLETED`) plus **3 retry/fault/abort states** (`RETRY_GRASP`, `ABORTED`, `ERROR`).

### Complete Nominal Cycle (16 Stages)

| # | Enum State (`PickPlaceState`) | Terminal Display Label | Description |
|---|---|---|---|
| 1 | `HOME` | `HOME` | Opens gripper and moves UR5e to safe home joint configuration. |
| 2 | `DETECTION` | `OBJECT DETECTION` | Waits for 3D detections on `/vision/detections` and `/vision/detection_status`. |
| 3 | `VALIDATE_DETECTION` | `CONFIDENCE VALIDATION` | Checks `raw_valid`, minimum `confidence_threshold`, and finite/unit quaternion. |
| 4 | `TRANSFORM_CAMERA_TO_BASE` | `TRANSFORMATION` | Transforms object pose from `camera_color_optical_frame` to `base_link` via TF2 and checks workspace bounds. |
| 5 | `CHECK_REACHABILITY` | `REACHABILITY CHECK` | Calls MoveIt 2 `/compute_ik` (with collision checking) for pre-grasp, grasp, lift, place approach, and place poses. |
| 6 | `MOVE_TO_PRE_GRASP` | `PRE-GRASP` | Plans and moves UR5e to `approach_distance_m` (`0.12 m`) above the object. |
| 7 | `MOVE_TO_GRASP` | `GRASP` | Descends linearly in joint-space target to grasp height (`tcp_offset_z_m = 0.14 m`). |
| 8 | `CLOSE_GRIPPER` | `CLOSE GRIPPER` | Sends `CLOSE` to `gripper_iodd_node` and waits for actuator settling (`settling_delay_sec`). |
| 9 | `VERIFY_GRIP` | `VERIFY GRIP` | Evaluates gripper feedback (`GripperClosed` and `PartGripped`). |
| 10 | `LIFT_OBJECT` | `LIFT` | Only entered when `GripperClosed == 1` and `PartGripped == 1`; lifts by `lift_distance_m` (`0.15 m`). |
| 11 | `MOVE_TO_PLACE` | `MOVE TO PLACE` | Moves to `place_pose` approach and descends to place pose. |
| 12 | `OPEN_GRIPPER` | `OPEN` | Sends `OPEN` command to release the object. |
| 13 | `VERIFY_RELEASE` | `VERIFY RELEASE` | Confirms `gripper_closed == 0` and `part_gripped == 0`. |
| 14 | `RETREAT` | `RETREAT` | Retreats upward by `retreat_distance_m` (`0.12 m`). |
| 15 | `RETURN_HOME` | `RETURN HOME` | Plans and returns UR5e to the `HOME` joint configuration. |
| 16 | `COMPLETED` | `COMPLETED` | Cycle finished successfully. |

### Failed-Grasp Retry & Safe Abort (`RETRY_GRASP`, `ABORTED`, `ERROR`)

If after closing and settling (`CLOSE_GRIPPER` -> `VERIFY_GRIP`), feedback reports **`GripperClosed == 1` and `PartGripped == 0`**:

1. **Never lifts an empty gripper:** `LIFT_OBJECT` and `MOVE_TO_PLACE` are blocked.
2. **Logs & Reopens:** Logs the missed grasp (`[WARNING] Edge Case (Missed Grasp)`), reopens the gripper (`OPEN`), and waits for settling.
3. **Retries up to `max_grasp_retries` (default `1`):** Transitions to `RETRY_GRASP`, re-closes the gripper at the active target pose, and verifies grip again.
   - If attempt 2 succeeds (`PartGripped == 1`): logs `[SUCCESS] Retry Successful` and resumes `LIFT_OBJECT -> ... -> COMPLETED`.
   - If retries are exhausted: retreats safely (`RETREAT`), never carries an empty gripper to the place zone, and terminates in **`ABORTED` (`SAFE ABORT`)**.
4. **System / Broker Fault (`ERROR`):** Missing MQTT connection, gripper `ERROR`, or unrecoverable MoveIt motion failure transitions immediately to `ERROR`.

---

## 11. MQTT Communication

Inside the container, Eclipse Mosquitto listens on **`127.0.0.1:1883`** (also mapped to host `127.0.0.1:1883`). Full schemas are in [docs/mqtt_protocol.md](docs/mqtt_protocol.md).

### Topics Overview

| Topic | Direction | Rate / Type | Purpose |
|---|---|---|---|
| `twogrip/process_data/out` | Node -> Gripper | Cyclic (`10 Hz`) | Command bits (`open_cmd`, `close_cmd`), `gripping_force`, and dynamic IODD packed `process_data_out_hex`. |
| `twogrip/process_data/in` | Gripper -> Controller | Cyclic (`10 Hz`) | Gripper FSM `state`, `gripper_closed`, `part_gripped`, `fault`, `gripping_force`, `cycle_counter`, `mqtt_connected`, `iodd_loaded`, `iodd_source`, `mode`. |
| `twogrip/process_data/in/external` | External Master -> Node | Event | Accepts external `ProcessDataIn` JSON (`gripper_closed`, `part_gripped`, `fault`) or `raw_hex` bytes decoded via the loaded IODD layout. |
| `twogrip/command` | Client -> Node | Event | Accepts `OPEN`, `CLOSE`, `RESET` commands with `command_id` deduplication and optional `open_cmd` / `close_cmd` flags. |
| `twogrip/status` | Node -> Client | Event | Reports command acceptance, duplicate ignoring, conflict rejections, and malformed JSON errors. |
| `twogrip/param/read/request` / `response` | Acyclic RPC | Request/Reply | Reads IODD parameter by `(index, subindex)` enforcing `accessRights`. |
| `twogrip/param/write/request` / `response` | Acyclic RPC | Request/Reply | Writes IODD parameter enforcing `ro` rejection and IODD data type / value bounds. |

### Actual Payload Examples

**Cyclic `twogrip/process_data/out` (published when synthetic fixture or vendor IODD XML is loaded):**
```json
{
  "command_id": "pp-close-a1b2c3d4",
  "open_cmd": false,
  "close_cmd": true,
  "gripping_force": 50,
  "iodd_loaded": true,
  "iodd_source": "synthetic_fixture",
  "mode": "simulation_adapter",
  "timestamp": 1234.5678,
  "process_data_out_hex": "0232",
  "process_data_out_bits": 16
}
```

**Cyclic `twogrip/process_data/in` (missed-grasp state example):**
```json
{
  "state": "CLOSED",
  "gripper_closed": 1,
  "part_gripped": 0,
  "fault": 0,
  "gripping_force": 50,
  "cycle_counter": 1,
  "mqtt_connected": true,
  "iodd_loaded": true,
  "iodd_source": "synthetic_fixture",
  "mode": "simulation_adapter",
  "last_error": "",
  "timestamp": 1234.6012
}
```

**Acyclic Parameter Write — `GrippingForce` (Index `64`, `rw`, default `50`) Accepted:**
```json
// Publish to: twogrip/param/write/request
{"index": 64, "subindex": 0, "value": 75, "request_id": "w-64"}

// Response on: twogrip/param/write/response
{"ok": true, "request_id": "w-64", "index": 64, "subindex": 0, "value": 75, "reason": "OK"}
```

**Acyclic Parameter Write — `CycleCounter` (Index `65`, `ro`) Rejected:**
```json
// Publish to: twogrip/param/write/request
{"index": 65, "subindex": 0, "value": 99, "request_id": "w-65"}

// Response on: twogrip/param/write/response
{"ok": false, "request_id": "w-65", "index": 65, "subindex": 0, "value": 1, "reason": "Write rejected: parameter CycleCounter (65.0) is read-only"}
```

---

## 12. Configuration

Runtime parameters are stored in YAML under `ros2_ws/src/ur5e_pick_place/config/` (bind-mounted read-only into the container in `docker-compose.yml`) and environment variables in `docker-compose.yml`:

| Config File / Env Var | Key Parameters | Default | Description |
|---|---|---|---|
| `vision_params.yaml` | `scenario`, `confidence_threshold`, `publish_rate_hz`, `workspace_bounds` | `all`, `0.70`, `2.0` | Controls simulated detection scenarios, confidence threshold, and UR5e workspace box/radial limits. |
| `gripper_params.yaml` | `simulation_mode`, `settling_delay_sec`, `command_timeout_sec`, `sim_part_present` | `true`, `0.4`, `3.0`, `true` | Enables synthetic IODD simulation fallback, actuator settling timing, and simulated object contact. |
| `pick_place_params.yaml` | `auto_start`, `max_grasp_retries`, `place_pose`, `velocity_scaling`, `acceleration_scaling` | `true`, `1`, `(0.35, -0.35, 0.16)`, `0.18`, `0.15` | Configures automatic startup cycle, retry count, drop coordinates, and MoveIt trajectory speed limits. |
| `LOG_MODE` (env) | `NORMAL` or `DEBUG` | `NORMAL` | `NORMAL` renders clean HMI terminal output; `DEBUG` streams full raw ROS 2, Gazebo, MoveIt 2, and MQTT logs. |
| `launch_web_ui` / `web_ui_port` | ROS launch arguments | `true` / `8080` | Enables/configures the HTTP/SSE Web Dashboard. |

You can also adjust vision scenarios, `confidence_threshold`, drop pose `(x, y, z)`, `max_grasp_retries`, and `sim_part_present` live at runtime through the Web Dashboard or via `ros2 param set`.

---

## 13. Failure Handling and Safety

- **Invalid / Low-Confidence / Out-of-Reach Detections:** `vision_publisher_node` and `pick_place_node` reject detections flagged `raw_valid=False`, non-unit or NaN quaternions, scores below `confidence_threshold`, missing TF2 transforms, or targets outside `workspace_bounds`.
- **MoveIt 2 IK & Collision Gate:** Every pick/place pose is checked via `/compute_ik` with workbench collision geometry loaded into MoveIt 2's planning scene before arm motion begins.
- **Conflicting Gripper Commands:** Simultaneous `open_cmd=true` and `close_cmd=true`, `OPEN` while `CLOSING`, or `CLOSE` while `OPENING` are rejected and reported on `twogrip/status`.
- **Missed Grasp Protection:** `GripperClosed=1, PartGripped=0` never advances to `LIFT_OBJECT`; the robot reopens, retries (`RETRY_GRASP`), and aborts cleanly (`ABORTED`) if retries fail.
- **Broker Disconnect & Watchdog:** Losing Mosquitto disconnects `gripper_iodd_node` (`DISCONNECTED`) and halts `pick_place_node` safely (`ERROR`).
- **Emergency Stop:** Publishing `true` to `/pick_place/emergency_stop` or clicking **E-STOP** in the Web UI cancels active MoveIt goals and aborts the cycle.

---

## 14. Testing and Verification

All reported results below were executed after the latest restructuring and console HMI updates. Full details are recorded in [docs/testing_report.md](docs/testing_report.md).

### A. Host Python Unit Tests (`33 / 33` Passed)

Run from the repository root (`PYTHONDONTWRITEBYTECODE=1` avoids local `__pycache__` clutter):

- **Linux / macOS / Git Bash:**
  ```bash
  PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=ros2_ws/src/ur5e_pick_place python3 -m unittest \
    ros2_ws/src/ur5e_pick_place/test/test_vision_core.py \
    ros2_ws/src/ur5e_pick_place/test/test_iodd_parser.py \
    ros2_ws/src/ur5e_pick_place/test/test_gripper_core.py \
    ros2_ws/src/ur5e_pick_place/test/test_pick_place_core.py \
    ros2_ws/src/ur5e_pick_place/test/test_workcell_assets.py \
    ros2_ws/src/ur5e_pick_place/test/test_web_ui.py \
    ros2_ws/src/ur5e_pick_place/test/test_console_formatter.py -v
  ```
- **Windows PowerShell:**
  ```powershell
  $env:PYTHONDONTWRITEBYTECODE = "1"
  $env:PYTHONPATH = "ros2_ws\src\ur5e_pick_place"
  python -m unittest ros2_ws/src/ur5e_pick_place/test/test_vision_core.py ros2_ws/src/ur5e_pick_place/test/test_iodd_parser.py ros2_ws/src/ur5e_pick_place/test/test_gripper_core.py ros2_ws/src/ur5e_pick_place/test/test_pick_place_core.py ros2_ws/src/ur5e_pick_place/test/test_workcell_assets.py ros2_ws/src/ur5e_pick_place/test/test_web_ui.py ros2_ws/src/ur5e_pick_place/test/test_console_formatter.py -v
  ```
- **Verified Result:** `33/33` passed (`0.690 s`, `0` failures, `0` errors) covering vision validation (`8`), IODD parser (`4`), gripper FSM/permissions (`7`), pick-and-place FSM/arbitrary retries (`5`), URDF/SDF/YAML/Web assets (`5`), HTTP/SSE Web UI (`2`), and console formatter (`2`).

### B. Docker ROS 2 + Mosquitto Integration Tests (`36 / 36` Passed)

```bash
docker compose run --rm -T ros2_app bash -lc "colcon test --packages-select ur5e_pick_place --event-handlers console_direct+ && colcon test-result --verbose"
```
- **Verified Result:** `36 passed in 77.42s` (`Summary: 36 tests, 0 errors, 0 failures, 0 skipped`), including live `rclpy` + TF2 (`test_vision_node_ros.py`), live `rclpy` + Mosquitto (`test_gripper_node_ros.py`), and multi-scenario `pick_place_node` ROS integration (`test_pick_place_node_ros.py`).

### C. Live Single-Container Gazebo + MoveIt 2 + Web UI Checks

Verified inside a live `docker compose up -d` single-container run (`ur5e_pick_place_app`, `1` Mosquitto process):
- **Nominal Cycle (`auto_start:=true`):** Completed all 16 stages (`COMPLETED`, `cycle_counter = 1`).
- **Missed-Grasp Retry Recovery:** Attempt 1 (`sim_part_present=false`) triggered `RETRY_GRASP`; restoring part presence before attempt 2 produced `Retry Successful` and `COMPLETED`.
- **Persistent Missed-Grasp Safe Abort:** Keeping `sim_part_present=false` exhausted retries (`attempt = 2`), retreated cleanly, and ended in `ABORTED` without entering `LIFT_OBJECT` or `MOVE_TO_PLACE`.
- **Conflicting MQTT Command:** Sending simultaneous `open_cmd: true` and `close_cmd: true` to `twogrip/command` logged `[WARNING] Edge Case (Conflicting Commands)` and rejected actuation.
- **Web UI & Logging Modes:** `http://127.0.0.1:8080/` returned `HTTP 200`; `LOG_MODE=NORMAL` saved `89,152` bytes of detailed logs to `/tmp/ur5e_system.log`; `LOG_MODE=DEBUG` streamed full Gazebo/MoveIt logs (`46,105` bytes); `SIGINT` exited cleanly with exit code `0`.

---

## 15. Expected Terminal Output

Below is an **example** captured from a verified `LOG_MODE=NORMAL` run (actual timings and scenario order can vary across runs):

```text
========================================================================
                    UR5e PICK AND PLACE APPLICATION
========================================================================
[INFO] ROS 2 Distribution : lyrical
[INFO] Robot Model        : ur5e
[INFO] Logging Mode       : NORMAL (set LOG_MODE=DEBUG for full ROS/Gazebo/MoveIt logs)
[INFO] Detailed Log File  : /tmp/ur5e_system.log
------------------------------------------------------------------------
[INFO] MQTT Broker        : Starting Mosquitto on 127.0.0.1:1883...
[OK] MQTT Broker        : Ready on 127.0.0.1:1883
[OK] Web UI Dashboard   : Online at http://127.0.0.1:8080
[OK] Gazebo Simulation  : Running (receiving simulated /clock)
[OK] Vision Publisher   : Online (/vision/detection_status)
[WARNING] Edge Case (Low-Confidence Detection): obj_low_conf_02 conf=0.42 < threshold=0.7 — skipped
[WARNING] Edge Case (Invalid Detection): obj_invalid_03 flagged invalid — skipped
[WARNING] Edge Case (Out-of-Reach Object): obj_out_of_ws_04 outside UR5e workspace — skipped
[OK] IODD Gripper Node  : Online (iodd_source=synthetic_fixture, mode=simulation_adapter)
[OK] MQTT Broker        : Connected (127.0.0.1:1883)
[OK] UR5e Robot         : Online (receiving /joint_states)
[OK] Pick & Place Node  : Online (/pick_place/state)
------------------------------------------------------------------------
[OK] SYSTEM READY
[INFO] ROS 2 Distribution : lyrical
[INFO] Robot Model        : ur5e
[INFO] MQTT Connection    : 127.0.0.1:1883 (connected)
[INFO] IODD Source        : synthetic_fixture (simulation_adapter)
[INFO] Nodes Active       : vision_publisher_node, gripper_iodd_node, pick_place_node, web_ui_node
------------------------------------------------------------------------
[INFO] Stage: HOME                  | Obj=none (conf=n/a) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: OBJECT DETECTION      | Obj=none (conf=n/a) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: CONFIDENCE VALIDATION | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: TRANSFORMATION        | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: REACHABILITY CHECK    | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: PRE-GRASP             | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: GRASP                 | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=0 | Cycles(ok=0, fail=0)
[INFO] Stage: CLOSE GRIPPER         | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: VERIFY GRIP           | Obj=obj_valid_01 (conf=0.95) | Gripper=CLOSING (closed=0, part=0) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: LIFT                  | Obj=obj_valid_01 (conf=0.95) | Gripper=GRIP_VERIFIED (closed=1, part=1) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: MOVE TO PLACE         | Obj=obj_valid_01 (conf=0.95) | Gripper=GRIP_VERIFIED (closed=1, part=1) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: OPEN                  | Obj=obj_valid_01 (conf=0.95) | Gripper=GRIP_VERIFIED (closed=1, part=1) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: VERIFY RELEASE        | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: RETREAT               | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=1 | Cycles(ok=0, fail=0)
[INFO] Stage: RETURN HOME           | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=1 | Cycles(ok=0, fail=0)
[SUCCESS] Stage: COMPLETED             | Obj=obj_valid_01 (conf=0.95) | Gripper=IDLE (closed=0, part=0) | Attempt=1 | Cycles(ok=1, fail=0)
```

### Understanding Output Labels

- **`[OK]`:** A real health check or live telemetry feed came online (Mosquitto responding, `/clock` active, `/joint_states` active, or node online).
- **`[INFO]`:** System configuration details or normal stage progression (`HOME` through `RETURN HOME`, plus `Retry Started`).
- **`[WARNING]`:** Edge case detected from live data (rejected detection, missed grasp `GripperClosed=1, PartGripped=0`, conflicting MQTT command, or `Safe Abort`).
- **`[SUCCESS]`:** Retry recovery succeeded or a pick-and-place cycle finished (`COMPLETED`, incrementing `Cycles(ok=...)`).
- **`[ERROR]`:** Critical failure such as MQTT broker disconnect, missing IODD XML in strict mode, or abnormal container exit.

---

## 16. Debug Mode and Logs

- **Enable full verbose output (streams all ROS 2, Gazebo, MoveIt 2, and MQTT logs to the terminal):**
  - Linux / macOS / Git Bash:
    ```bash
    LOG_MODE=DEBUG docker compose up
    ```
  - Windows PowerShell:
    ```powershell
    $env:LOG_MODE="DEBUG"; docker compose up
    ```
  *(In PowerShell, reset afterward with `$env:LOG_MODE="NORMAL"`.)*
- **Inspect detailed logs while running in `NORMAL` mode:**
  Full stdout/stderr from ROS 2, Gazebo, and MoveIt 2 is always written inside the container to `/tmp/ur5e_system.log`:
  ```bash
  docker exec ur5e_pick_place_app tail -n 100 /tmp/ur5e_system.log
  ```

---

## 17. How to Stop the Application

- Press **`Ctrl + C`** in the terminal running `docker compose up`. `docker/entrypoint.sh` forwards `SIGINT` to the ROS 2 / Gazebo / MoveIt 2 process group, flushes logs, stops Mosquitto, and prints:
  ```text
  [OK] Clean shutdown complete. Detailed logs saved to /tmp/ur5e_system.log.
  ```
- If launched in detached mode (`docker compose up -d`), run:
  ```bash
  docker compose down
  ```

---

## 18. Known Limitations

1. **Vendor `TwoGrip-TG200-IODD1.1.xml` Not Yet Supplied:** The original vendor IODD file is absent from `ros2_ws/src/ur5e_pick_place/config/iodd/`. Dynamic XML parsing is verified against `ros2_ws/src/ur5e_pick_place/test/fixtures/synthetic_iodd_fixture.xml`, and **physical vendor IO-Link hardware validation remains pending**.
2. **Simulation Gripper Adapter:** Without a physical IO-Link master or hardware plugin, Gazebo models a fixed gripper geometry on `tool0` (`gripper_tcp` at `+0.14 m`) while contact/grasp physics feedback is simulated in `gripper_iodd_node` via `/gripper/sim_object_present` and `force_empty_grasp`.
3. **Docker Image Size (`10 GB`):** The image uses `osrf/ros:lyrical-desktop` with full `ur_simulation_gz`, `ur_moveit_config`, `ur_robot_driver`, Gazebo Sim, MoveIt 2, and Mosquitto dependencies preserved so no simulation or driver packages are missing.

---

## 19. Vendor IODD XML Setup

When the official vendor XML file becomes available:

1. Place it at:
   ```text
   ros2_ws/src/ur5e_pick_place/config/iodd/TwoGrip-TG200-IODD1.1.xml
   ```
   `_resolve_default_iodd_path()` checks `config/iodd/` (which is bind-mounted into the container) before any fallback and selects `TwoGrip-TG200-IODD1.1.xml` automatically (`iodd_source = "vendor_iodd"`).
2. Run in strict hardware mode (`simulation_mode:=false`):
   ```bash
   docker compose run --rm ros2_app ros2 launch ur5e_pick_place pick_place.launch.py simulation_mode:=false
   ```

---

## 20. Documentation and Additional Resources

- **Architecture & TF Frames:** [docs/system_architecture.md](docs/system_architecture.md)
- **MQTT Topic & Payload Specification:** [docs/mqtt_protocol.md](docs/mqtt_protocol.md)
- **ROS 2 Lyrical Dependency Report:** [docs/dependency_compatibility_report.md](docs/dependency_compatibility_report.md)
- **Testing Report:** [docs/testing_report.md](docs/testing_report.md)
- **Live Gazebo + MoveIt 2 Root-Cause & Verification Report:** [docs/live_simulation_verification_report.md](docs/live_simulation_verification_report.md)
- **Requirements Compliance Audit:** [docs/final_requirements_audit.md](docs/final_requirements_audit.md)
- **Git History Records:** [git_commit_history.txt](git_commit_history.txt) and [git_push_history.txt](git_push_history.txt)

### Summary of Additional Files Beyond a Minimal 3-Node Scaffold

- `docker/Dockerfile` & `docker/entrypoint.sh` — Single-container ROS 2 Lyrical + Gazebo + MoveIt 2 + Mosquitto runtime, broker readiness check, `NORMAL`/`DEBUG` log supervision, and clean `SIGINT` teardown.
- `docker-compose.yml` & `docker-compose.gui.yml` — Loopback-bound single-service Compose configuration (`127.0.0.1:1883`, `127.0.0.1:8080`) plus optional X11 GUI override.
- `mosquitto/config/mosquitto.conf` — Local Mosquitto 2.x configuration (`listener 1883`, `persistence false`).
- `ur5e_pick_place/{vision,gripper,pick_place}/*_core.py` & `iodd_parser.py` — Pure-Python logic modules allowing millisecond host unit testing without ROS/Gazebo.
- `ur5e_pick_place/web_ui/*`, `web_ui/*`, `ur5e_pick_place/console/*` — Optional bonus Web HMI Dashboard and `NORMAL`/`DEBUG` terminal monitor.
- `urdf/ur5e_workcell.urdf.xacro`, `worlds/pick_place_workcell.sdf`, `config/*.yaml`, `test/fixtures/synthetic_iodd_fixture.xml`, `test/test_*.py` — Gazebo simulation workcell, externalized configs, synthetic IODD test fixture, and automated test suite.
