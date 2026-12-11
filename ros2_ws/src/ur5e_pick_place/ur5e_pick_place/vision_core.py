"""Pure domain logic for simulated vision detections and workspace validation."""

from dataclasses import dataclass
import math
from typing import Dict, List, Optional, Tuple


VALID_STATUS = 'VALID'
LOW_CONFIDENCE_STATUS = 'LOW_CONFIDENCE'
INVALID_DETECTION_STATUS = 'INVALID_DETECTION'
OUT_OF_WORKSPACE_STATUS = 'OUT_OF_WORKSPACE'
TF_UNAVAILABLE_STATUS = 'TF_UNAVAILABLE'

VALID_SCENARIOS = ('all', 'valid', 'low_confidence', 'invalid', 'out_of_workspace')


@dataclass(frozen=True)
class PoseData:
    """3D pose representation with position (meters) and unit quaternion."""

    x: float
    y: float
    z: float
    qx: float
    qy: float
    qz: float
    qw: float

    def to_dict(self) -> Dict[str, Dict[str, float]]:
        """Serialize pose to a JSON-friendly dictionary."""
        return {
            'position': {'x': self.x, 'y': self.y, 'z': self.z},
            'orientation': {'x': self.qx, 'y': self.qy, 'z': self.qz, 'w': self.qw},
        }


@dataclass(frozen=True)
class SimulatedDetection:
    """Simulated object detection expressed in the camera optical frame."""

    object_id: str
    object_class: str
    camera_pose: PoseData
    confidence: float
    raw_valid: bool
    camera_frame_id: str


@dataclass(frozen=True)
class WorkspaceBounds:
    """Reachable robot workspace limits in the robot base frame (meters)."""

    x_min: float = 0.15
    x_max: float = 0.80
    y_min: float = -0.55
    y_max: float = 0.55
    z_min: float = 0.02
    z_max: float = 0.60
    r_min: float = 0.18
    r_max: float = 0.82


@dataclass(frozen=True)
class EvaluatedDetection:
    """Detection after confidence, validity, TF2, and workspace checks."""

    detection: SimulatedDetection
    base_frame_id: str
    base_pose: Optional[PoseData]
    valid: bool
    validity_status: str

    def to_status_dict(self) -> Dict[str, object]:
        """Serialize evaluated detection status for diagnostic topic publishing."""
        return {
            'object_id': self.detection.object_id,
            'object_class': self.detection.object_class,
            'camera_frame_id': self.detection.camera_frame_id,
            'base_frame_id': self.base_frame_id,
            'camera_pose': self.detection.camera_pose.to_dict(),
            'base_pose': self.base_pose.to_dict() if self.base_pose is not None else None,
            'confidence': round(self.detection.confidence, 4),
            'valid': self.valid,
            'validity_status': self.validity_status,
        }


def is_pose_valid(pose: PoseData, quat_tol: float = 1e-3) -> bool:
    """Check that pose components are finite and quaternion is unit-length."""
    values = (pose.x, pose.y, pose.z, pose.qx, pose.qy, pose.qz, pose.qw)
    if not all(math.isfinite(v) for v in values):
        return False
    quat_norm = math.sqrt(pose.qx**2 + pose.qy**2 + pose.qz**2 + pose.qw**2)
    return abs(quat_norm - 1.0) <= quat_tol


def is_within_workspace(pose: PoseData, bounds: WorkspaceBounds) -> bool:
    """Check whether a base-frame pose falls inside the UR5e reachable workspace."""
    if not (bounds.x_min <= pose.x <= bounds.x_max):
        return False
    if not (bounds.y_min <= pose.y <= bounds.y_max):
        return False
    if not (bounds.z_min <= pose.z <= bounds.z_max):
        return False
    radial_dist = math.hypot(pose.x, pose.y)
    return bounds.r_min <= radial_dist <= bounds.r_max


def evaluate_detection(
    detection: SimulatedDetection,
    base_pose: Optional[PoseData],
    base_frame_id: str,
    confidence_threshold: float,
    bounds: WorkspaceBounds,
) -> EvaluatedDetection:
    """Evaluate a simulated detection against validity, confidence, TF, and workspace rules."""
    if (
        not detection.raw_valid
        or not math.isfinite(detection.confidence)
        or not (0.0 <= detection.confidence <= 1.0)
        or not is_pose_valid(detection.camera_pose)
    ):
        return EvaluatedDetection(
            detection=detection,
            base_frame_id=base_frame_id,
            base_pose=base_pose,
            valid=False,
            validity_status=INVALID_DETECTION_STATUS,
        )

    if detection.confidence < confidence_threshold:
        return EvaluatedDetection(
            detection=detection,
            base_frame_id=base_frame_id,
            base_pose=base_pose,
            valid=False,
            validity_status=LOW_CONFIDENCE_STATUS,
        )

    if base_pose is None or not is_pose_valid(base_pose):
        return EvaluatedDetection(
            detection=detection,
            base_frame_id=base_frame_id,
            base_pose=None,
            valid=False,
            validity_status=TF_UNAVAILABLE_STATUS,
        )

    if not is_within_workspace(base_pose, bounds):
        return EvaluatedDetection(
            detection=detection,
            base_frame_id=base_frame_id,
            base_pose=base_pose,
            valid=False,
            validity_status=OUT_OF_WORKSPACE_STATUS,
        )

    return EvaluatedDetection(
        detection=detection,
        base_frame_id=base_frame_id,
        base_pose=base_pose,
        valid=True,
        validity_status=VALID_STATUS,
    )


def select_best_candidate(evaluated: List[EvaluatedDetection]) -> Optional[EvaluatedDetection]:
    """Return the highest-confidence valid in-workspace detection, if any."""
    valid_items = [item for item in evaluated if item.valid and item.base_pose is not None]
    if not valid_items:
        return None
    return max(valid_items, key=lambda item: item.detection.confidence)


def get_scenario_detections(scenario: str, camera_frame_id: str) -> List[SimulatedDetection]:
    """Build deterministic simulated detections for the requested test scenario.

    Camera optical frame defaults to an overhead mount at (0.50, 0.00, 1.10) in base_link
    with R_x(pi), so camera (cx, cy, cz) maps to base (0.50 + cx, -cy, 1.10 - cz).
    """
    if scenario not in VALID_SCENARIOS:
        raise ValueError(
            f"Unsupported scenario '{scenario}'. Expected one of {VALID_SCENARIOS}."
        )

    catalog: Dict[str, SimulatedDetection] = {
        'valid': SimulatedDetection(
            object_id='obj_valid_01',
            object_class='workpiece',
            camera_pose=PoseData(x=0.00, y=-0.15, z=0.95, qx=0.0, qy=0.0, qz=0.0, qw=1.0),
            confidence=0.95,
            raw_valid=True,
            camera_frame_id=camera_frame_id,
        ),
        'low_confidence': SimulatedDetection(
            object_id='obj_low_conf_02',
            object_class='workpiece',
            camera_pose=PoseData(x=-0.10, y=0.10, z=0.95, qx=0.0, qy=0.0, qz=0.0, qw=1.0),
            confidence=0.42,
            raw_valid=True,
            camera_frame_id=camera_frame_id,
        ),
        'invalid': SimulatedDetection(
            object_id='obj_invalid_03',
            object_class='workpiece',
            camera_pose=PoseData(x=0.05, y=0.05, z=0.95, qx=0.0, qy=0.0, qz=0.0, qw=1.0),
            confidence=0.88,
            raw_valid=False,
            camera_frame_id=camera_frame_id,
        ),
        'out_of_workspace': SimulatedDetection(
            object_id='obj_out_of_ws_04',
            object_class='workpiece',
            camera_pose=PoseData(x=0.85, y=-0.35, z=0.95, qx=0.0, qy=0.0, qz=0.0, qw=1.0),
            confidence=0.92,
            raw_valid=True,
            camera_frame_id=camera_frame_id,
        ),
    }

    if scenario == 'all':
        order: Tuple[str, ...] = ('valid', 'low_confidence', 'invalid', 'out_of_workspace')
        return [catalog[key] for key in order]
    return [catalog[scenario]]
