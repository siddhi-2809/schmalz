"""Pure state machine and safety rules for the UR5e pick-and-place controller."""

from dataclasses import dataclass
from enum import Enum
from typing import Callable, List, Optional

from ur5e_pick_place.vision.vision_core import (
    PoseData,
    SimulatedDetection,
    WorkspaceBounds,
    evaluate_detection,
    VALID_STATUS,
)


class PickPlaceState(str, Enum):
    """Explicit 15-step pick-and-place state machine plus recovery states."""

    HOME = 'HOME'
    DETECTION = 'DETECTION'
    VALIDATE_DETECTION = 'VALIDATE_DETECTION'
    TRANSFORM_CAMERA_TO_BASE = 'TRANSFORM_CAMERA_TO_BASE'
    CHECK_REACHABILITY = 'CHECK_REACHABILITY'
    MOVE_TO_PRE_GRASP = 'MOVE_TO_PRE_GRASP'
    MOVE_TO_GRASP = 'MOVE_TO_GRASP'
    CLOSE_GRIPPER = 'CLOSE_GRIPPER'
    VERIFY_GRIP = 'VERIFY_GRIP'
    RETRY_GRASP = 'RETRY_GRASP'
    LIFT_OBJECT = 'LIFT_OBJECT'
    MOVE_TO_PLACE = 'MOVE_TO_PLACE'
    OPEN_GRIPPER = 'OPEN_GRIPPER'
    VERIFY_RELEASE = 'VERIFY_RELEASE'
    RETREAT = 'RETREAT'
    RETURN_HOME = 'RETURN_HOME'
    COMPLETED = 'COMPLETED'
    ABORTED = 'ABORTED'
    ERROR = 'ERROR'


@dataclass(frozen=True)
class PickPlaceConfig:
    """Configurable motion, approach, timeout, and retry parameters."""

    confidence_threshold: float = 0.70
    approach_distance_m: float = 0.12
    retreat_distance_m: float = 0.12
    lift_distance_m: float = 0.15
    tcp_offset_z_m: float = 0.14
    place_pose: PoseData = PoseData(0.35, -0.35, 0.16, 1.0, 0.0, 0.0, 0.0)
    max_grasp_retries: int = 1
    motion_timeout_sec: float = 20.0
    gripper_timeout_sec: float = 5.0
    settling_delay_sec: float = 0.3
    workspace_bounds: WorkspaceBounds = WorkspaceBounds()


@dataclass(frozen=True)
class GripperFeedback:
    """Snapshot of gripper telemetry received from gripper_iodd_node."""

    state: str
    gripper_closed: int
    part_gripped: int
    mqtt_connected: bool
    iodd_loaded: bool = True
    last_error: str = ''


@dataclass(frozen=True)
class TransitionRecord:
    """Structured state transition record for logs and diagnostics."""

    previous_state: PickPlaceState
    new_state: PickPlaceState
    reason: str
    object_id: Optional[str]
    grasp_attempt: int


def compute_tool0_pose(
    object_base_pose: PoseData,
    tcp_offset_z_m: float,
    vertical_offset_m: float = 0.0,
) -> PoseData:
    """Compute tool0 target pose in base_link for a top-down grasp.

    In UR5e tool0, +Z points straight down toward the workbench when tool0
    orientation is (-sqrt(2)/2, sqrt(2)/2, 0, 0) in base_link (verified via FK
    at the elbow-up HOME pose). To place gripper_tcp at
    object_base_pose.z + vertical_offset, tool0 sits higher along base_link +Z
    by (tcp_offset_z_m + vertical_offset_m).
    """
    return PoseData(
        x=object_base_pose.x,
        y=object_base_pose.y,
        z=object_base_pose.z + tcp_offset_z_m + vertical_offset_m,
        qx=-0.70710678,
        qy=0.70710678,
        qz=0.0,
        qw=0.0,
    )


class PickPlaceControllerCore:
    """Orchestrates the 15-step pick-and-place logic independent of ROS transport."""

    def __init__(
        self,
        config: PickPlaceConfig,
        on_transition: Optional[Callable[[TransitionRecord], None]] = None,
    ) -> None:
        self.config = config
        self._on_transition = on_transition
        self.state = PickPlaceState.HOME
        self.current_detection: Optional[SimulatedDetection] = None
        self.base_object_pose: Optional[PoseData] = None
        self.grasp_attempt: int = 0
        self.abort_reason: str = ''
        self.history: List[TransitionRecord] = []

    def transition(self, new_state: PickPlaceState, reason: str) -> None:
        """Record and emit a structured state transition."""
        rec = TransitionRecord(
            previous_state=self.state,
            new_state=new_state,
            reason=reason,
            object_id=self.current_detection.object_id if self.current_detection else None,
            grasp_attempt=self.grasp_attempt,
        )
        self.state = new_state
        self.history.append(rec)
        if self._on_transition is not None:
            self._on_transition(rec)

    def reset(self) -> None:
        """Reset state machine back to HOME for a new pick-and-place cycle."""
        self.current_detection = None
        self.base_object_pose = None
        self.grasp_attempt = 0
        self.abort_reason = ''
        self.transition(PickPlaceState.HOME, 'Reset controller to HOME')

    def abort(self, reason: str, error: bool = False) -> None:
        """Abort safely on safety violation, broker disconnect, or unrecoverable failure."""
        self.abort_reason = reason
        target = PickPlaceState.ERROR if error else PickPlaceState.ABORTED
        self.transition(target, reason)

    def validate_camera_detection(
        self, detection: SimulatedDetection
    ) -> tuple[bool, str]:
        """Step 3: Validate raw detection flags, finite pose, and confidence threshold."""
        self.current_detection = detection
        self.transition(
            PickPlaceState.VALIDATE_DETECTION,
            f'Validating detection {detection.object_id} (confidence={detection.confidence:.2f})',
        )
        # Validate pre-TF fields using a dummy valid pose, then TF + workspace in Step 4.
        if not detection.raw_valid:
            return False, f'Detection {detection.object_id} flagged raw_valid=False'
        if detection.confidence < self.config.confidence_threshold:
            return (
                False,
                f'Confidence {detection.confidence:.2f} < threshold '
                f'{self.config.confidence_threshold:.2f}',
            )
        from ur5e_pick_place.vision.vision_core import is_pose_valid
        if not is_pose_valid(detection.camera_pose):
            return False, f'Detection {detection.object_id} has invalid pose or non-unit quaternion'
        return True, 'Detection metadata and confidence valid'

    def validate_transformed_pose(
        self, detection: SimulatedDetection, base_pose: Optional[PoseData], base_frame_id: str
    ) -> tuple[bool, str]:
        """Step 4: Verify TF2 camera->base transform succeeded and is within workspace."""
        self.transition(
            PickPlaceState.TRANSFORM_CAMERA_TO_BASE,
            f'Transforming {detection.object_id} from {detection.camera_frame_id} to {base_frame_id}',
        )
        evaluated = evaluate_detection(
            detection=detection,
            base_pose=base_pose,
            base_frame_id=base_frame_id,
            confidence_threshold=self.config.confidence_threshold,
            bounds=self.config.workspace_bounds,
        )
        if not evaluated.valid or evaluated.base_pose is None:
            return False, f'Pose validation failed: {evaluated.validity_status}'
        self.base_object_pose = evaluated.base_pose
        return True, f'Transformed pose within workspace ({evaluated.validity_status})'

    def check_broker_safety(self, feedback: Optional[GripperFeedback]) -> tuple[bool, str]:
        """Ensure gripper telemetry is available and Mosquitto broker is connected."""
        if feedback is None:
            return False, 'No gripper telemetry received'
        if not feedback.mqtt_connected or feedback.state == 'DISCONNECTED':
            return False, 'MQTT broker disconnected during pick-and-place operation'
        if feedback.state == 'ERROR':
            return False, f'Gripper entered ERROR state: {feedback.last_error}'
        return True, 'MQTT broker and gripper healthy'

    def evaluate_grip_feedback(self, feedback: GripperFeedback) -> tuple[str, str]:
        """Step 9: Decide next action after gripper close settles.

        Returns tuple (action, reason) where action is one of:
        - 'WAIT': gripper still closing
        - 'LIFT': GripperClosed == 1 and PartGripped == 1 -> proceed to LIFT_OBJECT
        - 'RETRY': GripperClosed == 1 and PartGripped == 0 with retries remaining
        - 'ABORT': retries exhausted or gripper fault
        """
        if not feedback.mqtt_connected or feedback.state == 'DISCONNECTED':
            return 'ABORT', 'MQTT broker disconnected during grip verification'
        if feedback.state == 'ERROR':
            return 'ABORT', f'Gripper error during grasp: {feedback.last_error}'
        if feedback.state in ('IDLE', 'OPENING', 'CLOSING'):
            return 'WAIT', f'Waiting for gripper to finish closing (state={feedback.state})'

        if feedback.gripper_closed == 1 and feedback.part_gripped == 1:
            return 'LIFT', 'Grip verified (GripperClosed=1, PartGripped=1)'

        if feedback.gripper_closed == 1 and feedback.part_gripped == 0:
            if self.grasp_attempt <= self.config.max_grasp_retries:
                return (
                    'RETRY',
                    f'Empty grasp detected on attempt {self.grasp_attempt} '
                    '(GripperClosed=1, PartGripped=0); reopening to retry',
                )
            return (
                'ABORT',
                f'Grasp retry failed after {self.grasp_attempt} attempts '
                '(GripperClosed=1, PartGripped=0); aborting safely without lifting',
            )

        return 'ABORT', f'Unexpected gripper state during VERIFY_GRIP: {feedback.state}'
