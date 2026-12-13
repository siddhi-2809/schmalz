"""Pure-Python HMI console formatter and telemetry state tracker."""

from dataclasses import dataclass, field
import os
from typing import Any, Dict, List, Optional, Set, Tuple


STAGE_LABELS: Dict[str, str] = {
    'HOME': 'HOME',
    'DETECTION': 'OBJECT DETECTION',
    'VALIDATE_DETECTION': 'CONFIDENCE VALIDATION',
    'TRANSFORM_CAMERA_TO_BASE': 'TRANSFORMATION',
    'CHECK_REACHABILITY': 'REACHABILITY CHECK',
    'MOVE_TO_PRE_GRASP': 'PRE-GRASP',
    'MOVE_TO_GRASP': 'GRASP',
    'CLOSE_GRIPPER': 'CLOSE GRIPPER',
    'VERIFY_GRIP': 'VERIFY GRIP',
    'RETRY_GRASP': 'RETRY GRASP',
    'LIFT_OBJECT': 'LIFT',
    'MOVE_TO_PLACE': 'MOVE TO PLACE',
    'OPEN_GRIPPER': 'OPEN',
    'VERIFY_RELEASE': 'VERIFY RELEASE',
    'RETREAT': 'RETREAT',
    'RETURN_HOME': 'RETURN HOME',
    'COMPLETED': 'COMPLETED',
    'ABORTED': 'SAFE ABORT',
    'ERROR': 'ERROR',
}


def format_startup_banner(log_mode: str = 'NORMAL', log_file: str = '/tmp/ur5e_system.log') -> List[str]:
    """Return the standardized application startup header lines."""
    mode = log_mode.strip().upper() or 'NORMAL'
    return [
        '========================================================================',
        '                    UR5e PICK AND PLACE APPLICATION',
        '========================================================================',
        f'[INFO] ROS 2 Distribution : {os.environ.get("ROS_DISTRO", "lyrical")}',
        '[INFO] Robot Model        : ur5e',
        f'[INFO] Logging Mode       : {mode} (set LOG_MODE=DEBUG for full ROS/Gazebo/MoveIt output)',
        f'[INFO] Detailed Log File  : {log_file}',
        '------------------------------------------------------------------------',
    ]


@dataclass
class ConsoleMonitorState:
    """Tracks real observed runtime telemetry without fabricating events."""

    ros_distro: str = field(default_factory=lambda: os.environ.get('ROS_DISTRO', 'lyrical'))
    robot_model: str = 'ur5e'
    mqtt_endpoint: str = '127.0.0.1:1883'
    web_ui_url: str = 'http://127.0.0.1:8080'

    # Readiness flags (set strictly by real observed events)
    mqtt_ready: bool = False
    gazebo_ready: bool = False
    robot_ready: bool = False
    vision_node_ready: bool = False
    gripper_node_ready: bool = False
    pick_place_node_ready: bool = False
    web_ui_ready: bool = False
    system_info_printed: bool = False

    # Live telemetry snapshots
    mqtt_connected: Optional[bool] = None
    iodd_source: str = 'unknown'
    gripper_mode: str = 'unknown'
    gripper_state: str = 'DISCONNECTED'
    gripper_closed: int = 0
    part_gripped: int = 0
    cycle_counter: int = 0

    current_stage: str = 'IDLE'
    active_object_id: Optional[str] = None
    grasp_attempt: int = 0
    successful_cycles: int = 0
    failed_cycles: int = 0
    retry_started_for_cycle: bool = False

    detection_confidences: Dict[str, float] = field(default_factory=dict)
    reported_edge_cases: Set[Tuple[str, str, str]] = field(default_factory=set)
    last_vision_scenario: Optional[str] = None
    last_mqtt_error_key: Optional[str] = None
    last_pp_key: Optional[Tuple[str, str, int, Optional[str]]] = None

    def mark_gazebo_ready(self) -> List[str]:
        if self.gazebo_ready:
            return []
        self.gazebo_ready = True
        lines = ['[OK] Gazebo Simulation  : Running (receiving simulated /clock)']
        lines.extend(self._maybe_system_info())
        return lines

    def mark_robot_ready(self) -> List[str]:
        if self.robot_ready:
            return []
        self.robot_ready = True
        lines = ['[OK] UR5e Robot         : Online (receiving /joint_states)']
        lines.extend(self._maybe_system_info())
        return lines

    def mark_web_ui_ready(self) -> List[str]:
        if self.web_ui_ready:
            return []
        self.web_ui_ready = True
        return [f'[OK] Web UI Dashboard   : Online at {self.web_ui_url}']

    def on_vision_status(self, payload: Dict[str, Any]) -> List[str]:
        lines: List[str] = []
        if not self.vision_node_ready:
            self.vision_node_ready = True
            lines.append('[OK] Vision Publisher   : Online (/vision/detection_status)')

        scenario = str(payload.get('scenario', ''))
        if self.last_vision_scenario is not None and scenario != self.last_vision_scenario:
            self.reported_edge_cases.clear()
        self.last_vision_scenario = scenario

        threshold = payload.get('confidence_threshold')
        for det in payload.get('detections', []):
            obj_id = str(det.get('object_id', 'unknown'))
            conf = float(det.get('confidence', 0.0))
            self.detection_confidences[obj_id] = conf
            status = str(det.get('validity_status', 'UNKNOWN'))
            key = (scenario, obj_id, status)
            if key in self.reported_edge_cases:
                continue
            if status == 'LOW_CONFIDENCE':
                self.reported_edge_cases.add(key)
                lines.append(
                    f'[WARNING] Edge Case (Low-Confidence Detection): {obj_id} '
                    f'conf={conf:.2f} < threshold={threshold} — skipped'
                )
            elif status == 'OUT_OF_WORKSPACE':
                self.reported_edge_cases.add(key)
                lines.append(
                    f'[WARNING] Edge Case (Out-of-Reach Object): {obj_id} '
                    f'outside UR5e workspace — skipped'
                )
            elif status == 'INVALID_DETECTION':
                self.reported_edge_cases.add(key)
                lines.append(
                    f'[WARNING] Edge Case (Invalid Detection): {obj_id} '
                    f'flagged invalid — skipped'
                )

        lines.extend(self._maybe_system_info())
        return lines

    def on_gripper_state(self, payload: Dict[str, Any]) -> List[str]:
        lines: List[str] = []
        if not self.gripper_node_ready:
            self.gripper_node_ready = True
            self.iodd_source = str(payload.get('iodd_source', 'unknown'))
            self.gripper_mode = str(payload.get('mode', 'unknown'))
            lines.append(
                f'[OK] IODD Gripper Node  : Online '
                f'(iodd_source={self.iodd_source}, mode={self.gripper_mode})'
            )

        self.iodd_source = str(payload.get('iodd_source', self.iodd_source))
        self.gripper_mode = str(payload.get('mode', self.gripper_mode))
        self.gripper_state = str(payload.get('state', self.gripper_state))
        self.gripper_closed = int(payload.get('gripper_closed', 0))
        self.part_gripped = int(payload.get('part_gripped', 0))
        self.cycle_counter = int(payload.get('cycle_counter', self.cycle_counter))

        connected = bool(payload.get('mqtt_connected', False))
        if self.mqtt_connected is None:
            self.mqtt_connected = connected
            if connected:
                self.mqtt_ready = True
                lines.append(f'[OK] MQTT Broker        : Connected ({self.mqtt_endpoint})')
            else:
                lines.append(f'[WARNING] MQTT Broker   : Waiting for connection ({self.mqtt_endpoint})')
        elif connected != self.mqtt_connected:
            self.mqtt_connected = connected
            if connected:
                self.mqtt_ready = True
                lines.append(f'[OK] MQTT Broker        : Reconnected ({self.mqtt_endpoint})')
            else:
                lines.append(f'[ERROR] MQTT Broker     : Disconnected from {self.mqtt_endpoint}!')

        if not bool(payload.get('iodd_loaded', True)) and self.gripper_state == 'ERROR':
            err = str(payload.get('last_error', 'IODD load failure'))
            if err != self.last_mqtt_error_key:
                self.last_mqtt_error_key = err
                lines.append(f'[ERROR] Gripper IODD    : {err}')

        lines.extend(self._maybe_system_info())
        return lines

    def on_mqtt_status(self, payload: Dict[str, Any]) -> List[str]:
        if payload.get('ok', True) or payload.get('duplicate', False):
            return []
        reason = str(payload.get('reason') or payload.get('error') or 'Rejected gripper command')
        if 'conflict' in reason.lower() or 'simultaneous' in reason.lower():
            return [f'[WARNING] Edge Case (Conflicting Commands): {reason}']
        return [f'[WARNING] Gripper Command Rejected: {reason}']

    def on_pick_place_state(self, payload: Dict[str, Any]) -> List[str]:
        lines: List[str] = []
        if not self.pick_place_node_ready:
            self.pick_place_node_ready = True
            lines.append('[OK] Pick & Place Node  : Online (/pick_place/state)')
            lines.extend(self._maybe_system_info())

        state = str(payload.get('state', 'UNKNOWN'))
        reason = str(payload.get('reason', ''))
        obj_id = payload.get('object_id')
        attempt = int(payload.get('grasp_attempt', 0) or 0)

        dedup_key = (state, reason, attempt, obj_id)
        if dedup_key == self.last_pp_key:
            return lines
        self.last_pp_key = dedup_key

        stage_label = STAGE_LABELS.get(state, state)
        self.current_stage = stage_label
        self.active_object_id = obj_id
        self.grasp_attempt = attempt

        if state == 'HOME':
            self.retry_started_for_cycle = False

        conf = self.detection_confidences.get(obj_id) if obj_id else None
        conf_str = f'{conf:.2f}' if conf is not None else 'n/a'

        if state == 'RETRY_GRASP':
            self.retry_started_for_cycle = True
            lines.append(
                f'[WARNING] Edge Case (Missed Grasp): GripperClosed=1, PartGripped=0 '
                f'for {obj_id or "object"} — aborting lift & opening gripper'
            )
            lines.append(
                f'[INFO] Retry Started    : Attempt #{attempt + 1} for {obj_id or "object"}'
            )

        if state == 'LIFT_OBJECT' and attempt > 1 and self.retry_started_for_cycle:
            self.retry_started_for_cycle = False
            lines.append(
                f'[SUCCESS] Retry Successful: Part gripped on attempt #{attempt} '
                f'for {obj_id or "object"}'
            )

        if state == 'COMPLETED':
            self.successful_cycles += 1
            tag = '[SUCCESS]'
        elif state == 'ABORTED':
            self.failed_cycles += 1
            lower_r = reason.lower()
            if 'unreachable' in lower_r or 'ik' in lower_r:
                lines.append(f'[WARNING] Edge Case (Out-of-Reach Target): {reason}')
            elif 'partgripped=0' in lower_r or 'retry failed' in lower_r:
                lines.append(
                    f'[WARNING] Edge Case (Missed Grasp Retry Exhausted): {reason}'
                )
            lines.append(
                f'[WARNING] Safe Abort     : {reason} (empty gripper NOT carried to place)'
            )
            tag = '[WARNING]'
        elif state == 'ERROR':
            self.failed_cycles += 1
            lines.append(f'[ERROR] Safe Abort (Error): {reason}')
            tag = '[ERROR]'
        else:
            tag = '[INFO]'

        lines.append(
            f'{tag} Stage: {stage_label:<21} | '
            f'Obj={obj_id or "none"} (conf={conf_str}) | '
            f'Gripper={self.gripper_state} (closed={self.gripper_closed}, '
            f'part={self.part_gripped}) | '
            f'Attempt={attempt} | '
            f'Cycles(ok={self.successful_cycles}, fail={self.failed_cycles})'
        )
        return lines

    def _maybe_system_info(self) -> List[str]:
        if self.system_info_printed:
            return []
        if not (
            self.gazebo_ready
            and self.robot_ready
            and self.vision_node_ready
            and self.gripper_node_ready
            and self.pick_place_node_ready
            and self.mqtt_ready
        ):
            return []
        self.system_info_printed = True
        nodes_online = [
            'vision_publisher_node',
            'gripper_iodd_node',
            'pick_place_node',
        ]
        if self.web_ui_ready:
            nodes_online.append('web_ui_node')
        return [
            '------------------------------------------------------------------------',
            '[OK] SYSTEM READY',
            f'[INFO] ROS 2 Distribution : {self.ros_distro}',
            f'[INFO] Robot Model        : {self.robot_model}',
            f'[INFO] MQTT Connection    : {self.mqtt_endpoint} (connected)',
            f'[INFO] IODD Source        : {self.iodd_source} ({self.gripper_mode})',
            f'[INFO] Nodes Active       : {", ".join(nodes_online)}',
            '------------------------------------------------------------------------',
        ]
