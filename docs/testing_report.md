# Testing Report — UR5e Pick-and-Place

This report records executed and observed verification results across host unit tests, Docker ROS 2 integration tests, and live Gazebo + MoveIt 2 + Mosquitto simulation.

## 1. Host Unit Tests (`31` Unit Tests Passed)

Command run in PowerShell on Windows host (`task-1132`):
```powershell
$env:PYTHONPATH = "ros2_ws\src\ur5e_pick_place"
python -m unittest ros2_ws/src/ur5e_pick_place/test/test_vision_core.py ros2_ws/src/ur5e_pick_place/test/test_iodd_parser.py ros2_ws/src/ur5e_pick_place/test/test_gripper_core.py ros2_ws/src/ur5e_pick_place/test/test_pick_place_core.py ros2_ws/src/ur5e_pick_place/test/test_workcell_assets.py ros2_ws/src/ur5e_pick_place/test/test_web_ui.py -v
```

- `test_vision_core.py` (**8/8 passed**): valid object, low-confidence, configurable threshold, invalid flag, NaN/zero/non-unit quaternion, out-of-workspace, missing TF, scenario catalog & best candidate.
- `test_iodd_parser.py` (**4/4 passed**): dynamic parsing of synthetic IODD 1.1 fixture (`GrippingForce` index 64, `CycleCounter` index 65, `RecordT` subindices 70.1/70.2), dynamic `ProcessDataOut`/`ProcessDataIn` bit packing & unpacking, missing file error, invalid root/malformed XML rejection.
- `test_gripper_core.py` (**7/7 passed**): strict mode refusal without IODD XML, `OPEN`/`CLOSE` settling & `GRIP_VERIFIED` + `CycleCounter`, empty grasp (`GripperClosed=1, PartGripped=0` -> `CLOSED`), parameter permission & range/type validation, dynamic `ProcessDataOut` hex packing & `raw_hex` `ProcessDataIn` unpacking, conflicting/duplicate commands, MQTT disconnect & command timeout.
- `test_pick_place_core.py` (**5/5 passed**): `compute_tool0_pose` TCP + approach offset with `q=(-0.70710678, 0.70710678, 0, 0)`, pre/post-TF detection filtering, grip verification & retry-then-abort policy, configurable retry limits (`0`, `1`, `2`) at arbitrary pick/drop poses, MQTT broker disconnect safety stop.
- `test_workcell_assets.py` (**5/5 passed**): Gazebo SDF world models (`workbench`, `place_zone`, `workpiece_01`, `workpiece_02`, `workpiece_out_of_ws`), URDF/Xacro frames (`gripper_base_link`, `gripper_tcp`, `camera_link`, `camera_color_optical_frame`), YAML param files, Web UI static assets (`index.html`, `style.css`, `app.js`), absence of fabricated `TwoGrip-TG200-IODD1.1.xml`.
- `test_web_ui.py` (**2/2 passed**): `WebUIStateStore` gripper/pick-and-place state + event stream tracking, and `QuietThreadingHTTPServer` HTTP static serving + `/api/state` + POST action callbacks.

## 2. Docker ROS 2 `colcon test` Suite (Executed After Single-Container + Web UI Integration — `34/34` Passed)

Command run inside single container `sclazcam-ros2_app:latest` (`task-1132`) with supervised in-container Mosquitto (`127.0.0.1:1883`):
```bash
docker compose run --rm -T ros2_app bash -lc "colcon test --packages-select ur5e_pick_place --event-handlers console_direct+ && colcon test-result --verbose"
```
Result: **`34 passed in 85.84s` (`Summary: 34 tests, 0 errors, 0 failures, 0 skipped`)**:
- `test_gripper_core.py` (7/7)
- `test_gripper_node_ros.py` (1/1 — live Mosquitto + `rclpy` with synthetic IODD fixture, dynamic `process_data_out_hex`, `raw_hex` MQTT `ProcessDataIn` decoding, unknown/out-of-range rejections, and vendor-XML precedence checks)
- `test_iodd_parser.py` (4/4)
- `test_pick_place_core.py` (5/5)
- `test_pick_place_node_ros.py` (1/1 — nominal 15-step cycle, empty grasp retry success, persistent empty grasp abort without lift, low-confidence rejection, IK unreachable, motion failure, mid-motion emergency stop, arbitrary Object B/Drop B retry + `max_grasp_retries=0,2`, broker disconnect)
- `test_vision_core.py` (8/8)
- `test_vision_node_ros.py` (1/1 — live `rclpy` + `tf2_ros`)
- `test_web_ui.py` (2/2 — `WebUIStateStore` + `QuietThreadingHTTPServer` HTTP/POST endpoints)
- `test_workcell_assets.py` (5/5)

## 3. Live UR5e Gazebo + MoveIt 2 + Mosquitto Simulation (Executed After Final Edit — `3/3` Scenarios Passed)

Full logs and root-cause analysis are documented in [live_simulation_verification_report.md](live_simulation_verification_report.md). Summary from `task-743`:
- **Runtime parameters**: `velocity_scaling = 0.18`, `acceleration_scaling = 0.15`, `motion_timeout_sec = 60.0`.
- **Cycle 1 (`auto_start=true`)**: `COMPLETED` through all 15 steps including `OPEN_GRIPPER -> VERIFY_RELEASE -> RETREAT -> RETURN_HOME`; final gripper `IDLE` (`gripper_closed=0, part_gripped=0, cycle_counter=1`); `elbow_joint` max tracking error during `MOVE_TO_PLACE` = `0.006448 rad` (`2068` samples).
- **Cycle 2 (`START` trigger)**: `COMPLETED` identically after `self._core.reset()`; final gripper `IDLE` (`cycle_counter=2`); `elbow_joint` max tracking error during `MOVE_TO_PLACE` = `0.006078 rad` (`2044` samples).
- **Cycle 3 (`/gripper/sim_object_present=false`)**: `RETRY_GRASP -> RETREAT -> ABORTED` (`LIFT_OBJECT` and `MOVE_TO_PLACE` never entered; `cycle_counter=4`, final gripper `IDLE`).
- **MoveIt & controller summary**: `20/20` `"Solution was found and executed."`, `20/20` `"Goal reached, success!"`, `0` `PLACE_APPROACH` planning failures, `0` `PATH_TOLERANCE_VIOLATED`, and clean `SIGINT` exit (`0`).

- **Single-container + Web UI live `docker compose up -d` verification (`task-1142`)**: Confirmed **1 container** (`ur5e_pick_place_app`) exposing `127.0.0.1:1883->1883/tcp` and `127.0.0.1:8080->8080/tcp`, live HTTP/SSE `http://localhost:8080` serving `/api/state` and `/api/events`, Cycle 1 via `/api/pick_place/trigger` reaching `COMPLETED` (`cycle_counter=1`, TF2 `gripper_tcp=(0.4904, 0.1311, 0.3487)`), acyclic IODD MQTT RPC via Web UI (`/api/gripper/param/write` setting index `64` to `75` and rejecting read-only index `65`), `/api/gripper/sim_part` (`present=false`) triggering `RETRY_GRASP -> RETREAT -> ABORTED` without entering `LIFT_OBJECT`, and clean `SIGINT` exit (`CONTAINER_SIGINT_EXIT_CODE=0`). Earlier `task-1021`/`task-1045` also verified failed-app exit teardown (`FAILED_APP_EXIT_CODE=42`, `0` lingering containers).

## 4. Remaining Out-of-Scope / Unverified Item

1. **Physical TwoGrip-TG200 Hardware Validation**: `TwoGrip-TG200-IODD1.1.xml` is not supplied in the project workspace (`config/iodd/TwoGrip-TG200-IODD1.1.xml` is absent), so hardware-specific IODD mappings remain intentionally disabled and untested against physical hardware; only explicit `simulation_adapter` mode and synthetic XML test fixtures were executed.
