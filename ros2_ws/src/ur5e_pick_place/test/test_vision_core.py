"""Unit tests for vision_core detection validation and scenario generation."""

import math
import unittest

from ur5e_pick_place.vision.vision_core import (
    INVALID_DETECTION_STATUS,
    LOW_CONFIDENCE_STATUS,
    OUT_OF_WORKSPACE_STATUS,
    PoseData,
    SimulatedDetection,
    TF_UNAVAILABLE_STATUS,
    VALID_STATUS,
    WorkspaceBounds,
    evaluate_detection,
    get_scenario_detections,
    is_pose_valid,
    is_within_workspace,
    select_best_candidate,
)


DEFAULT_BOUNDS = WorkspaceBounds()


def _make_detection(
    object_id: str = 'obj_test',
    confidence: float = 0.90,
    raw_valid: bool = True,
    camera_pose: PoseData = PoseData(0.0, 0.0, 0.95, 0.0, 0.0, 0.0, 1.0),
) -> SimulatedDetection:
    return SimulatedDetection(
        object_id=object_id,
        object_class='workpiece',
        camera_pose=camera_pose,
        confidence=confidence,
        raw_valid=raw_valid,
        camera_frame_id='camera_color_optical_frame',
    )


class TestVisionCore(unittest.TestCase):
    """Tests covering valid, low-confidence, invalid, TF-missing, and out-of-workspace cases."""

    def test_valid_detection_passes(self) -> None:
        det = _make_detection(confidence=0.95, raw_valid=True)
        base_pose = PoseData(0.50, 0.15, 0.15, 1.0, 0.0, 0.0, 0.0)

        result = evaluate_detection(det, base_pose, 'base_link', 0.70, DEFAULT_BOUNDS)

        self.assertTrue(result.valid)
        self.assertEqual(result.validity_status, VALID_STATUS)
        self.assertEqual(result.base_pose, base_pose)

    def test_low_confidence_detection_rejected(self) -> None:
        det = _make_detection(confidence=0.42, raw_valid=True)
        base_pose = PoseData(0.40, -0.10, 0.15, 1.0, 0.0, 0.0, 0.0)

        result = evaluate_detection(det, base_pose, 'base_link', 0.70, DEFAULT_BOUNDS)

        self.assertFalse(result.valid)
        self.assertEqual(result.validity_status, LOW_CONFIDENCE_STATUS)

    def test_configurable_confidence_threshold_changes_outcome(self) -> None:
        det = _make_detection(confidence=0.80, raw_valid=True)
        base_pose = PoseData(0.45, 0.05, 0.15, 1.0, 0.0, 0.0, 0.0)

        strict_result = evaluate_detection(det, base_pose, 'base_link', 0.85, DEFAULT_BOUNDS)
        lenient_result = evaluate_detection(det, base_pose, 'base_link', 0.75, DEFAULT_BOUNDS)

        self.assertFalse(strict_result.valid)
        self.assertEqual(strict_result.validity_status, LOW_CONFIDENCE_STATUS)
        self.assertTrue(lenient_result.valid)
        self.assertEqual(lenient_result.validity_status, VALID_STATUS)

    def test_invalid_detection_flag_rejected(self) -> None:
        det = _make_detection(confidence=0.95, raw_valid=False)
        base_pose = PoseData(0.45, 0.05, 0.15, 1.0, 0.0, 0.0, 0.0)

        result = evaluate_detection(det, base_pose, 'base_link', 0.70, DEFAULT_BOUNDS)

        self.assertFalse(result.valid)
        self.assertEqual(result.validity_status, INVALID_DETECTION_STATUS)

    def test_invalid_pose_values_rejected(self) -> None:
        nan_pose = PoseData(math.nan, 0.0, 0.5, 0.0, 0.0, 0.0, 1.0)
        zero_quat = PoseData(0.5, 0.0, 0.2, 0.0, 0.0, 0.0, 0.0)
        non_unit_quat = PoseData(0.5, 0.0, 0.2, 1.0, 1.0, 1.0, 1.0)

        self.assertFalse(is_pose_valid(nan_pose))
        self.assertFalse(is_pose_valid(zero_quat))
        self.assertFalse(is_pose_valid(non_unit_quat))

        det_nan = _make_detection(camera_pose=nan_pose)
        result = evaluate_detection(det_nan, None, 'base_link', 0.70, DEFAULT_BOUNDS)
        self.assertFalse(result.valid)
        self.assertEqual(result.validity_status, INVALID_DETECTION_STATUS)

    def test_out_of_workspace_detection_rejected(self) -> None:
        det = _make_detection(confidence=0.92, raw_valid=True)
        far_pose = PoseData(1.35, 0.35, 0.15, 1.0, 0.0, 0.0, 0.0)
        low_z_pose = PoseData(0.45, 0.0, -0.05, 1.0, 0.0, 0.0, 0.0)
        too_close_pose = PoseData(0.05, 0.05, 0.15, 1.0, 0.0, 0.0, 0.0)

        self.assertFalse(is_within_workspace(far_pose, DEFAULT_BOUNDS))
        self.assertFalse(is_within_workspace(low_z_pose, DEFAULT_BOUNDS))
        self.assertFalse(is_within_workspace(too_close_pose, DEFAULT_BOUNDS))

        result = evaluate_detection(det, far_pose, 'base_link', 0.70, DEFAULT_BOUNDS)
        self.assertFalse(result.valid)
        self.assertEqual(result.validity_status, OUT_OF_WORKSPACE_STATUS)

    def test_tf_unavailable_rejected(self) -> None:
        det = _make_detection(confidence=0.95, raw_valid=True)

        result = evaluate_detection(det, None, 'base_link', 0.70, DEFAULT_BOUNDS)

        self.assertFalse(result.valid)
        self.assertEqual(result.validity_status, TF_UNAVAILABLE_STATUS)

    def test_scenario_catalog_and_best_candidate_selection(self) -> None:
        all_dets = get_scenario_detections('all', 'camera_color_optical_frame')
        self.assertEqual(len(all_dets), 4)

        # Simulate overhead camera transform R_x(pi) at (0.50, 0.00, 1.10)
        evaluated = []
        for det in all_dets:
            p = det.camera_pose
            base_pose = PoseData(0.50 + p.x, -p.y, 1.10 - p.z, 1.0, 0.0, 0.0, 0.0)
            evaluated.append(
                evaluate_detection(det, base_pose, 'base_link', 0.70, DEFAULT_BOUNDS)
            )

        statuses = {item.detection.object_id: item.validity_status for item in evaluated}
        self.assertEqual(statuses['obj_valid_01'], VALID_STATUS)
        self.assertEqual(statuses['obj_low_conf_02'], LOW_CONFIDENCE_STATUS)
        self.assertEqual(statuses['obj_invalid_03'], INVALID_DETECTION_STATUS)
        self.assertEqual(statuses['obj_out_of_ws_04'], OUT_OF_WORKSPACE_STATUS)

        best = select_best_candidate(evaluated)
        self.assertIsNotNone(best)
        self.assertEqual(best.detection.object_id, 'obj_valid_01')

        with self.assertRaises(ValueError):
            get_scenario_detections('nonexistent', 'camera_color_optical_frame')


if __name__ == '__main__':
    unittest.main()
