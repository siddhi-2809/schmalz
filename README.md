# UR5e Pick-and-Place ROS 2 Lyrical System

Containerized ROS 2 Lyrical Luth pick-and-place application for a simulated Universal Robots UR5e arm with Gazebo, MoveIt 2, Mosquitto MQTT, TF2, and dynamic IODD gripper integration.

## Project Structure

```text
sclazcam/
├── docker/
│   ├── Dockerfile                  # ROS 2 Lyrical + UR5e Gazebo + MoveIt 2 + vision_msgs + Python deps
│   └── entrypoint.sh               # Sources ROS workspace and execs target with signal forwarding
├── docker-compose.yml              # Mosquitto MQTT broker + ROS 2 app (headless default)
├── docker-compose.gui.yml          # Optional X11/WSLg GUI override
├── docs/
│   └── dependency_compatibility_report.md
├── mosquitto/
│   └── config/
│       └── mosquitto.conf          # Mosquitto 2.x listener 1883 + allow_anonymous true
└── ros2_ws/
    └── src/
        └── ur5e_pick_place/
            ├── config/
            │   ├── iodd/           # Place TwoGrip-TG200-IODD1.1.xml here
            │   └── vision_params.yaml
            ├── launch/
            │   └── vision.launch.py
            ├── resource/
            ├── test/
            │   ├── test_vision_core.py
            │   └── test_vision_node_ros.py
            ├── ur5e_pick_place/
            │   ├── __init__.py
            │   ├── vision_core.py
            │   └── vision_publisher_node.py
            ├── package.xml
            ├── setup.cfg
            └── setup.py
```

## Vision Node (`vision_publisher_node`)

### Coordinate Frames

- **`base_link`** (Robot Base Frame): UR5e manipulator base reference frame (`X` forward, `Y` left, `Z` up).
- **`camera_color_optical_frame`** (Camera Optical Frame): Overhead camera optical frame following ROS REP-103 (`+X` right, `+Y` down, `+Z` forward along optical axis).
- **TF2 Transform (`base_link` -> `camera_color_optical_frame`)**:
  - Default static mount in `config/vision_params.yaml`: translation `(0.50, 0.00, 1.10)` m, orientation `(qx=1.0, qy=0.0, qz=0.0, qw=0.0)` ($R_x(\pi)$, pointing straight down at the workbench).
  - `vision_publisher_node` broadcasts this static TF when `publish_static_camera_tf:=true` and transforms every detection from `camera_color_optical_frame` to `base_link` using `tf2_ros.Buffer` and `tf2_geometry_msgs`.

### Published Topics & Message Types

| Topic | Message Type | Frame | Description |
|---|---|---|---|
| `/vision/detections` | `vision_msgs/msg/Detection3DArray` | `camera_color_optical_frame` | All simulated detections in the active scenario with `id`, `class_id`, `score` (confidence), and 3D pose in camera coordinates. |
| `/vision/candidate_pose` | `geometry_msgs/msg/PoseStamped` | `base_link` | Highest-confidence valid detection inside the UR5e workspace, transformed via TF2. Not published if no candidate is valid. |
| `/vision/candidate_poses` | `geometry_msgs/msg/PoseArray` | `base_link` | All valid, in-workspace candidate poses transformed into `base_link` via TF2. |
| `/vision/detection_status` | `std_msgs/msg/String` | N/A (JSON) | Per-object diagnostic JSON containing `object_id`, `camera_frame_id`, `base_frame_id`, `camera_pose`, `base_pose`, `confidence`, `valid`, and `validity_status` (`VALID`, `LOW_CONFIDENCE`, `INVALID_DETECTION`, `OUT_OF_WORKSPACE`, `TF_UNAVAILABLE`). |
| `/vision/markers` | `visualization_msgs/msg/MarkerArray` | `base_link` | Color-coded RViz cube markers (green = valid, yellow = low confidence, red = invalid / out of workspace). |

### Configurable Parameters & Scenarios

Defined in [vision_params.yaml](ros2_ws/src/ur5e_pick_place/config/vision_params.yaml):

- `scenario` (`string`, default `"all"`): `"all"`, `"valid"`, `"low_confidence"`, `"invalid"`, `"out_of_workspace"` (supports live updates via `ros2 param set`).
- `confidence_threshold` (`double`, default `0.70`): Minimum confidence in `[0.0, 1.0]` required for a valid candidate.
- `publish_rate_hz` (`double`, default `2.0`): Detection publishing frequency.
- `camera_frame_id` (`string`, default `"camera_color_optical_frame"`), `base_frame_id` (`string`, default `"base_link"`).
- `publish_static_camera_tf` (`bool`, default `true`): Set `false` when an external URDF/TF broadcaster supplies the camera transform.
- `workspace_bounds.*`: Cartesian (`x_min/max`, `y_min/max`, `z_min/max`) and radial (`r_min/max`) reachability limits in `base_link`.

## Prerequisites & Setup

1. Place `TwoGrip-TG200-IODD1.1.xml` in `ros2_ws/src/ur5e_pick_place/config/iodd/TwoGrip-TG200-IODD1.1.xml` (required for upcoming gripper implementation).
2. Build and start the container stack (headless):
   ```bash
   docker compose up --build
   ```
   Or with GUI enabled on Linux/WSLg:
   ```bash
   docker compose -f docker-compose.yml -f docker-compose.gui.yml up --build
   ```
3. Stop cleanly with `Ctrl+C` or `docker compose down`.

## Testing the Vision Node

### Run Unit Tests (Host or Container)

- Pure-Python unit tests (from `ros2_ws/src/ur5e_pick_place`):
  ```bash
  python -m pytest test/test_vision_core.py -v
  ```
- Full ROS 2 Lyrical test suite inside Docker:
  ```bash
  docker compose run --rm ros2_app colcon test --packages-select ur5e_pick_place --event-handlers console_direct+
  ```

### Run & Inspect `vision_publisher_node` Inside Docker

```bash
# Terminal 1: Start Mosquitto + vision_publisher_node
docker compose up --build

# Terminal 2: Inspect topics and switch scenarios
docker compose exec ros2_app ros2 topic echo /vision/candidate_pose --once
docker compose exec ros2_app ros2 topic echo /vision/detection_status --once
docker compose exec ros2_app ros2 param set /vision_publisher_node scenario low_confidence
docker compose exec ros2_app ros2 param set /vision_publisher_node confidence_threshold 0.96
```

See [docs/dependency_compatibility_report.md](docs/dependency_compatibility_report.md) for package compatibility details and verification status.
