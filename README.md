# UR5e Pick-and-Place System (ROS 2 Lyrical Luth)

## 1. Project Overview

Containerized ROS 2 Lyrical Luth pick-and-place application for a simulated Universal Robots UR5e manipulator using Gazebo Jetty (`ur_simulation_gz`), MoveIt 2, TF2 coordinate transforms, simulated 3D vision detections, Eclipse Mosquitto MQTT, and dynamic IODD 1.1 XML gripper configuration.

> **Important hardware & fallback note:** `TwoGrip-TG200-IODD1.1.xml` was not present in the starter archive and was not found via public IODDfinder searches for gripper/actuator/clamp entries. When `TwoGrip-TG200-IODD1.1.xml` is absent, `gripper_iodd_node` in `simulation_mode:=true` cleanly falls back to `test/fixtures/synthetic_iodd_fixture.xml` (`iodd_source='synthetic_fixture'`, `mode='simulation_adapter'`) to exercise dynamic XML parsing and bit packing without claiming vendor hardware compatibility. In strict hardware mode (`simulation_mode:=false`), missing vendor XML puts the node safely into `ERROR`.

## 2. Architecture Diagram

See full details in [docs/system_architecture.md](docs/system_architecture.md).

```text
[Mosquitto :1883] <---MQTT---> [gripper_iodd_node] <---> [pick_place_node (15-step FSM)]
                                                                 ^           |
[vision_publisher_node] ---(/vision/detections + TF2)------------+           |
                                                                             v
[Gazebo Jetty (UR5e + Workcell)] <---(FollowJointTrajectory)--- [MoveIt 2 move_group]
```

**Implemented ROS 2 Python nodes (`rclpy`):**
1. `vision_publisher_node`: Simulated 3D object detector with scenario injection, confidence/quaternion/workspace filtering, TF2 camera-to-base transforms, and RViz markers.
   - **Vision Data Flow:** Publishes raw camera-frame `vision_msgs/Detection3DArray` (`/vision/detections`, `camera_color_optical_frame`) -> transforms valid detections via `tf2_ros` into `base_link` -> filters `raw_valid`, finite/unit quaternions, `confidence >= confidence_threshold`, and workspace bounds -> publishes `/vision/candidate_pose`, `/vision/candidate_poses`, `/vision/detection_status`, and `/vision/markers`.
2. `gripper_iodd_node`: Dynamic `defusedxml` IODD 1.1 parser, state machine, parameter permission store, and Mosquitto MQTT bridge.
3. `pick_place_node`: 15-step pick-and-place state machine using TF2, MoveIt 2 IK/planning/collision checking, grip verification, arbitrary-point/location retry, and safety aborts.
4. `web_ui_node`: Lightweight stdlib HTTP/SSE industrial HMI dashboard (`http://localhost:8080`, `127.0.0.1:8080:8080`) streaming live gripper status LEDs, `CycleCounter`, `GrippingForce`, `ProcessDataOut` hex frame, 15-step pick-and-place pipeline stepper, TF2 `gripper_tcp` / 2D workcell SVG + UR5e joint telemetry, vision filtering controls, missed-grasp fault injection, dynamic drop-target/retry config, acyclic IODD MQTT RPC tests, and Emergency Stop.

**Container Architecture (`docker-compose.yml`, Genuine Single Container):**
- `docker compose up --build` builds and starts **one single container** (`ur5e_pick_place_app`, image `sclazcam-ros2_app:latest`, `10 GB`) containing Eclipse Mosquitto (`127.0.0.1:1883`), ROS 2 Lyrical Luth, Gazebo Sim 10.7.0 (Jetty), MoveIt 2, and all three `rclpy` nodes (`vision_publisher_node`, `gripper_iodd_node`, `pick_place_node`).
- `docker/entrypoint.sh` starts `mosquitto -c /etc/mosquitto/mosquitto.conf`, polls `127.0.0.1:1883` via `mosquitto_pub` with a bounded timeout (`15 s`) for genuine broker readiness, sources ROS 2 Lyrical, launches the ROS application under `set -m` job control, and cleanly stops both the ROS/Gazebo/MoveIt process group and Mosquitto on `SIGINT`/`SIGTERM` or application exit (`exit "${APP_EXIT}"`).

## 3. Technology Stack

- **OS / ROS 2:** Ubuntu 26.04 (`Resolute Raccoon`), ROS 2 Lyrical Luth (`osrf/ros:lyrical-desktop`)
- **Simulation & Motion Planning:** Gazebo Sim 10.7.0 (Jetty), `ur_simulation_gz`, `ur_description`, `ur_moveit_config`, `gz_ros2_control`, `joint_trajectory_controller`, MoveIt 2
- **Middleware & Comms:** `rclpy`, `tf2_ros`, `tf2_geometry_msgs`, `vision_msgs`, `moveit_msgs`, Eclipse Mosquitto 2.x, `python3-paho-mqtt` (v2.x), `python3-defusedxml`

## 4. Folder Structure

```text
sclazcam/
├── docker/
│   ├── Dockerfile
│   └── entrypoint.sh
├── docker-compose.yml              # Single-container headless stack (Mosquitto + ROS 2 + Gazebo + MoveIt 2)
├── docker-compose.gui.yml          # Optional X11/WSLg GUI override (Gazebo GUI + RViz2)
├── docs/
│   ├── dependency_compatibility_report.md
│   ├── final_requirements_audit.md
│   ├── live_simulation_verification_report.md
│   ├── mqtt_protocol.md
│   ├── system_architecture.md
│   └── testing_report.md
├── git_commit_history.txt
├── git_push_history.txt
├── mosquitto/config/mosquitto.conf
└── ros2_ws/src/ur5e_pick_place/
    ├── config/
    │   ├── iodd/README.md          # Place TwoGrip-TG200-IODD1.1.xml here
    │   ├── gripper_params.yaml
    │   ├── pick_place_params.yaml
    │   └── vision_params.yaml
    ├── launch/
    │   ├── pick_place.launch.py    # Full integrated simulation + 3 nodes
    │   └── vision.launch.py        # Standalone vision node
    ├── test/
    │   ├── fixtures/synthetic_iodd_fixture.xml
    │   ├── test_gripper_core.py
    │   ├── test_gripper_node_ros.py
    │   ├── test_iodd_parser.py
    │   ├── test_pick_place_core.py
    │   ├── test_pick_place_node_ros.py
    │   ├── test_vision_core.py
    │   ├── test_vision_node_ros.py
    │   └── test_workcell_assets.py
    ├── ur5e_pick_place/
    │   ├── gripper_core.py
    │   ├── gripper_iodd_node.py
    │   ├── iodd_parser.py
    │   ├── pick_place_core.py
    │   ├── pick_place_node.py
    │   ├── vision_core.py
    │   ├── vision_publisher_node.py
    │   ├── web_ui_core.py
    │   └── web_ui_node.py
    ├── web_ui/
    │   ├── app.js
    │   ├── index.html
    │   └── style.css
    ├── urdf/ur5e_workcell.urdf.xacro
    ├── worlds/pick_place_workcell.sdf
    ├── package.xml
    ├── setup.cfg
    └── setup.py
```

## 4A. Declared Additional Files & Engineering Justification

All files added beyond a minimal 3-node Python scaffold are explicitly declared below:

| File | Why It Is Needed |
|---|---|
| `docker/Dockerfile` & `docker/entrypoint.sh` | Single-container ROS 2 Lyrical Luth + Gazebo Jetty + MoveIt 2 + UR5e + Mosquitto image with `--no-install-recommends`, broker readiness polling, `set -m` `SIGINT`/`SIGTERM` forwarding, and supervised teardown. |
| `docker-compose.yml` & `docker-compose.gui.yml` | Single-service Compose deployment (`ros2_app` on `127.0.0.1:1883` and `127.0.0.1:8080`), plus an optional X11/WSLg GUI override without bloating the default image. |
| `mosquitto/config/mosquitto.conf` | Configures in-container Mosquitto 2.x (`listener 1883`, `allow_anonymous true`, `persistence false`, `/tmp/mosquitto.log`) so `127.0.0.1:1883` works cleanly without cluttering ROS stdout. |
| `ur5e_pick_place/vision_core.py` | Pure-Python geometry, quaternion validation, confidence filtering, workspace bounds, and scenario definitions testable in milliseconds outside ROS/Gazebo. |
| `ur5e_pick_place/iodd_parser.py` | Secure `defusedxml` IODD 1.1 parser that extracts `ProcessDataIn`/`ProcessDataOut` bit layouts and `VariableCollection` parameters dynamically with zero hardcoded offsets. |
| `ur5e_pick_place/gripper_core.py` | Pure-Python gripper FSM (`IDLE`..`DISCONNECTED`), `GrippingForce`/`CycleCounter` permission checks, settling timer, conflict/duplicate rejection, and explicit `simulation_adapter`. |
| `ur5e_pick_place/pick_place_core.py` | Pure-Python 15-step pick-and-place FSM, TCP/approach offset math, broker safety guards, and missed-grasp retry-then-abort policy. |
| `ur5e_pick_place/web_ui_core.py` & `ur5e_pick_place/web_ui_node.py` | Pure-Python stdlib HTTP/SSE state store (`web_ui_core.py`) and ROS 2 + TF2 + MQTT bridge (`web_ui_node.py`) serving the optional bonus Web UI on port `8080` with zero extra pip/npm image bloat. |
| `web_ui/{index.html,style.css,app.js}` | Offline zero-CDN industrial HMI dashboard displaying live gripper status LEDs, `CycleCounter`, `ProcessDataOut` hex frame, 15-step pipeline stepper, SVG top-down workcell + joints, interactive fault/config controls, and SSE event log. |
| `test/fixtures/synthetic_iodd_fixture.xml` | Synthetic IODD 1.1 fixture used for unit/integration tests and `simulation_mode=true` dynamic-parsing fallback while vendor `TwoGrip-TG200-IODD1.1.xml` is unavailable. |
| `urdf/ur5e_workcell.urdf.xacro` & `worlds/pick_place_workcell.sdf` | Genuine Gazebo UR5e simulation workcell adding `gripper_base_link`, `gripper_tcp` (`+0.14 m`), overhead `camera_color_optical_frame`, workbench, `place_zone`, and pickable/out-of-workspace objects. |
| `config/*.yaml` & `config/iodd/README.md` | Externalized runtime parameters (`velocity_scaling=0.18`, `acceleration_scaling=0.15`, `confidence_threshold=0.70`, MQTT host/port) and placeholder directory for supplying `TwoGrip-TG200-IODD1.1.xml`. |
| `launch/pick_place.launch.py` & `launch/vision.launch.py` | Full integrated launch (Gazebo + controllers + MoveIt 2 + vision + gripper + pick-and-place + optional Web UI) and standalone vision launch with configurable CLI arguments. |
| `test/test_*.py` (including `test_web_ui.py`) | Automated core unit, HTTP/SSE Web UI, live `rclpy` + Mosquitto ROS 2 integration, and URDF/SDF/YAML asset validation suites (`31` host unit tests, `34` Docker `colcon` tests). |
| `docs/*.md`, `git_commit_history.txt`, `git_push_history.txt` | System architecture, ROS 2 Lyrical dependency compatibility report, MQTT protocol spec, testing/live verification reports, and exported Git submission history. |

## 5. Installation and Docker Setup

1. Install **Docker Desktop** (Windows WSL2 backend) or Docker Engine + Compose v2 on Linux.
2. **Windows OneDrive note:** OneDrive Files On-Demand (`CldFlt`) applies NTFS reparse tags (`0x9000a01a`) that can cause BuildKit `invalid file request` errors. Either keep the project outside OneDrive (e.g. `C:\Projects\sclazcam`) or pin/refresh local copies before building:
   ```powershell
   cmd /c "attrib +P -U C:\Users\siddh\OneDrive\Desktop\sclazcam\* /s /d"
   ```

## 6. Build Commands

```powershell
# Build the single-container application image
docker compose build ros2_app
```

Verified container image size:
- `sclazcam-ros2_app:latest`: `10 GB` (`osrf/ros:lyrical-desktop` + Mosquitto + Gazebo Jetty + MoveIt 2 + UR5e simulation packages)

## 7. Launch Commands

```powershell
# Fresh clone or one-command headless startup (Mosquitto + UR5e Gazebo + MoveIt 2 + all 4 nodes + Web UI at http://localhost:8080; Ctrl+C stops cleanly)
docker compose up --build

# Start without rebuilding on subsequent runs
docker compose up

# Optional GUI mode (Gazebo GUI + RViz2 on Linux / WSLg X11)
docker compose -f docker-compose.yml -f docker-compose.gui.yml up --build

# Standalone vision node only
docker compose run --rm ros2_app ros2 launch ur5e_pick_place vision.launch.py scenario:=all

# Clean shutdown
docker compose down
```

## 8. MQTT Topic Documentation

See [docs/mqtt_protocol.md](docs/mqtt_protocol.md) for full schemas. Inside the container Mosquitto listens on port `1883` (`MQTT_BROKER=127.0.0.1`, `allow_anonymous true` for local lab telemetry), and `docker-compose.yml` binds host port exposure strictly to `127.0.0.1:1883:1883` (loopback only).

| Topic | Direction | Purpose |
|---|---|---|
| `twogrip/process_data/out` | `gripper_iodd_node` -> Gripper | Cyclic `ProcessDataOut` (`open_cmd`, `close_cmd`, `gripping_force`) |
| `twogrip/process_data/in` | Gripper -> `gripper_iodd_node` | Cyclic `ProcessDataIn` (`state`, `gripper_closed`, `part_gripped`, `cycle_counter`) |
| `twogrip/process_data/in/external` | IO-Link Master -> Node | External `ProcessDataIn` feedback input |
| `twogrip/command` | Client -> `gripper_iodd_node` | JSON `OPEN`, `CLOSE`, `RESET` commands |
| `twogrip/status` | `gripper_iodd_node` -> Client | Command ack / duplicate / conflict / malformed JSON error |
| `twogrip/param/read/request` / `response` | Acyclic | Read IODD parameter by `(index, subindex)` |
| `twogrip/param/write/request` / `response` | Acyclic | Write IODD parameter enforcing `ro`/`rw` and datatype bounds |

## 9. Example MQTT Payloads

- **Write `GrippingForce` (index `64`, `rw`):**
  `{"index": 64, "subindex": 0, "value": 75, "request_id": "w-64"}`
- **Attempted write to `CycleCounter` (index `65`, `ro` -> rejected):**
  `{"index": 65, "subindex": 0, "value": 10, "request_id": "w-65"}` -> `{"ok": false, "reason": "Write rejected: parameter CycleCounter (65.0) is read-only", ...}`
- **Command:** `{"command": "CLOSE", "command_id": "cmd-001"}`

### 9A. Dynamic IODD Parameter Table (`synthetic_iodd_fixture.xml` Fallback Limits)

| Parameter Name | Index | Subindex | Access Rights | Data Type | Default | Source Note |
|---|---|---|---|---|---|---|
| `GrippingForce` | `64` | `0` | `rw` | `UIntegerT` (`8-bit`, `[10, 100]` in fixture) | `50` | Parsed dynamically from `<VariableCollection>` (synthetic fallback when vendor XML absent) |
| `CycleCounter` | `65` | `0` | `ro` | `UIntegerT` (`32-bit`) | `0` | Incremented on completed `CLOSE` strokes; writes rejected with `ok: false` |

## 10. Gripper State Machine

`DISCONNECTED` ↔ `IDLE` → `OPENING` → `IDLE`
`IDLE` → `CLOSING` → `GRIP_VERIFIED` (`GripperClosed=1, PartGripped=1`) **or** `CLOSED` (`GripperClosed=1, PartGripped=0`)
Any timeout / missing IODD (when `simulation_mode=false`) → `ERROR` (`RESET` returns to `IDLE`).

## 11. Pick-and-Place State Machine

15-step sequence: `HOME` → `DETECTION` → `VALIDATE_DETECTION` → `TRANSFORM_CAMERA_TO_BASE` → `CHECK_REACHABILITY` → `MOVE_TO_PRE_GRASP` → `MOVE_TO_GRASP` → `CLOSE_GRIPPER` → `VERIFY_GRIP` → (`RETRY_GRASP` on empty grasp) → `LIFT_OBJECT` → `MOVE_TO_PLACE` → `OPEN_GRIPPER` → `VERIFY_RELEASE` → `RETREAT` → `RETURN_HOME` → `COMPLETED` (or `ABORTED` / `ERROR`).

## 12. Failure-Handling Behavior

- **Vision filtering:** Rejects `raw_valid=false`, NaN/non-unit quaternions, `confidence < confidence_threshold`, missing TF2 transforms, and out-of-workspace targets.
- **Empty grasp (`GripperClosed=1, PartGripped=0`):** Never lifts; logs failure, reopens gripper, retries (`RETRY_GRASP`), verifies again, and aborts safely (`RETREAT` + `ABORTED`) if retry fails.
- **MQTT disconnect / malformed payloads:** `gripper_iodd_node` transitions to `DISCONNECTED`; `pick_place_node` aborts immediately (`ERROR`).
- **MoveIt IK / planning failure / E-stop:** Aborts safely without executing unsafe motions.

## 13. Test Commands and Actual Results

```powershell
# 1. Host unit tests (31/31 passed)
$env:PYTHONPATH = "ros2_ws\src\ur5e_pick_place"
python -m unittest ros2_ws/src/ur5e_pick_place/test/test_vision_core.py ros2_ws/src/ur5e_pick_place/test/test_iodd_parser.py ros2_ws/src/ur5e_pick_place/test/test_gripper_core.py ros2_ws/src/ur5e_pick_place/test/test_pick_place_core.py ros2_ws/src/ur5e_pick_place/test/test_workcell_assets.py ros2_ws/src/ur5e_pick_place/test/test_web_ui.py -v

# 2. Full ROS 2 + Mosquitto integration & unit suite inside Docker (34/34 passed)
docker compose run --rm ros2_app bash -c "colcon test --packages-select ur5e_pick_place --event-handlers console_direct+ && colcon test-result --verbose"

# 3. Edge-case vision scenario checks (valid | low_confidence | invalid | out_of_workspace | all)
docker compose run --rm ros2_app ros2 launch ur5e_pick_place vision.launch.py scenario:=low_confidence

# 4. Trigger repeated cycle or simulate failed empty grasp while pick_place.launch.py is running
docker compose exec ros2_app ros2 topic pub --once /pick_place/trigger std_msgs/msg/String "{data: 'START'}"
docker compose exec ros2_app ros2 topic pub --once /gripper/sim_object_present std_msgs/msg/Bool "{data: false}"
docker compose exec ros2_app ros2 topic pub --once /pick_place/emergency_stop std_msgs/msg/Bool "{data: true}"

# 5. Verify MQTT parameter permissions against in-container localhost Mosquitto (index 64 rw accepted, index 65 ro rejected)
docker compose exec ros2_app mosquitto_pub -h 127.0.0.1 -p 1883 -t twogrip/param/write/request -m '{"index":64,"subindex":0,"value":75,"request_id":"w-64"}'
docker compose exec ros2_app mosquitto_pub -h 127.0.0.1 -p 1883 -t twogrip/param/write/request -m '{"index":65,"subindex":0,"value":99,"request_id":"w-65"}'
```

### Live Web UI Dashboard (`http://localhost:8080`)
When starting the container (`docker compose up --build`), `web_ui_node` serves an offline, zero-CDN industrial HMI dashboard bound to `127.0.0.1:8080:8080` (`launch_web_ui:=true web_ui_port:=8080`):
- **Live Gripper & IODD Telemetry**: LED indicators for `GripperClosed`, `PartGripped`, `Fault`, `OpenCmd`, `CloseCmd`, and `MQTT Link`, plus `CycleCounter`, `GrippingForce`, `ProcessDataOut` hex frame, `iodd_source`, and execution mode (`simulation_adapter` / `vendor_iodd`).
- **15-Step Pick-and-Place Pipeline**: Interactive stepper tracking `HOME -> ... -> COMPLETED` / `ABORTED`, plus **Start Cycle**, **Auto-Start**, **Missed Grasp Toggle** (`/gripper/sim_object_present`), and **Emergency Stop**.
- **2D Workcell Map & UR5e Joint Telemetry**: Top-down `base_link` SVG showing the UR5e base, reach ring, overhead camera, pickable/filtered detections, drop zone, live TF2 `gripper_tcp` crosshair, and all 6 UR5e joint angles.
- **Vision Filtering, Dynamic Drop & Acyclic IODD MQTT RPC**: Runtime `confidence_threshold` and scenario controls, configurable drop `(x, y, z)` and `max_grasp_retries`, live MQTT RPC buttons (`Write GrippingForce (64)` and `Test RO Reject CycleCounter (65)`), plus a real-time SSE `/api/events` audit log.

Executed results are recorded in [docs/testing_report.md](docs/testing_report.md), [docs/live_simulation_verification_report.md](docs/live_simulation_verification_report.md), and [docs/final_requirements_audit.md](docs/final_requirements_audit.md).

**Expected Successful Execution Output:**
```text
[gripper_iodd_node] TwoGrip-TG200-IODD1.1.xml absent; loaded synthetic test fixture (.../synthetic_iodd_fixture.xml) as dynamic-IODD simulation fallback (NOT vendor hardware data).
[pick_place_node] [STATE] HOME -> DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE -> CHECK_REACHABILITY -> MOVE_TO_PRE_GRASP -> MOVE_TO_GRASP -> CLOSE_GRIPPER -> VERIFY_GRIP -> LIFT_OBJECT -> MOVE_TO_PLACE -> OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME -> COMPLETED
[joint_trajectory_controller] Goal reached, success!
```

**Verifying Clean `Ctrl+C` Shutdown:**
1. Press `Ctrl+C` (`SIGINT`) in the terminal running `docker compose up` (or send `docker kill --signal=SIGINT ur5e_pick_place_app`).
2. Confirm `docker/entrypoint.sh` forwards `SIGINT` to the ROS 2 / Gazebo / MoveIt 2 process group (`CONTAINER_SIGINT_EXIT_CODE=0`), stops the supervised `mosquitto` process, and `docker ps -a` / `docker compose down` leaves zero running or orphaned processes/containers.

## 14. Known Limitations

- **Actual `TwoGrip-TG200-IODD1.1.xml` integration is PENDING**: the vendor IODD file has not been supplied in `ros2_ws/src/ur5e_pick_place/config/iodd/`, so actual vendor `ProcessDataOut`/`ProcessDataIn` bit offsets, parameter limits, and physical IO-Link hardware compatibility remain unverified. Dynamic XML parsing is currently verified only against `test/fixtures/synthetic_iodd_fixture.xml`.
- **Simulated gripper adapter**: without a physical IO-Link master or TwoGrip hardware plugin, Gazebo runs with an explicit `simulation_adapter` geometry on `tool0` (`gripper_tcp` at `+0.14 m`) where part presence is controlled via `/gripper/sim_object_present` and `force_empty_grasp`.
- **Docker image footprint**: `sclazcam-ros2_app:latest` is `10 GB` due to `osrf/ros:lyrical-desktop`, Gazebo Jetty, MoveIt 2, UR5e simulation dependencies, and Mosquitto.

## 15. How to Supply the Real IODD XML

1. Place the official file at `ros2_ws/src/ur5e_pick_place/config/iodd/TwoGrip-TG200-IODD1.1.xml` (or any valid vendor `*.xml` in `config/iodd/`). Because `./ros2_ws/src/ur5e_pick_place/config` is bind-mounted in `docker-compose.yml` and searched automatically by `_resolve_default_iodd_path`, the vendor XML takes precedence over the synthetic fallback.
2. Run in strict IODD mode (`simulation_mode:=false`):
   ```powershell
   docker compose run --rm ros2_app ros2 launch ur5e_pick_place pick_place.launch.py simulation_mode:=false
   ```
