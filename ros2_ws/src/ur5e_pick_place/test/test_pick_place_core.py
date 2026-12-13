"""Unit tests for PickPlaceControllerCore state transitions, safety, and retry rules."""

import unittest

from ur5e_pick_place.pick_place.pick_place_core import (
    GripperFeedback,
    PickPlaceConfig,
    PickPlaceControllerCore,
    PickPlaceState,
    compute_tool0_pose,
)
from ur5e_pick_place.vision.vision_core import PoseData, SimulatedDetection


def _make_det(confidence: float = 0.95, raw_valid: bool = True) -> SimulatedDetection:
    return SimulatedDetection(
        object_id='obj_01',
        object_class='workpiece',
        camera_pose=PoseData(0.0, -0.15, 0.95, 0.0, 0.0, 0.0, 1.0),
        confidence=confidence,
        raw_valid=raw_valid,
        camera_frame_id='camera_color_optical_frame',
    )


class TestPickPlaceCore(unittest.TestCase):
    """Tests 15-step state transitions, validation, broker safety, and retry policy."""

    def test_compute_tool0_pose_accounts_for_tcp_and_approach(self) -> None:
        obj = PoseData(0.50, 0.15, 0.15, 1.0, 0.0, 0.0, 0.0)
        pre = compute_tool0_pose(obj, tcp_offset_z_m=0.14, vertical_offset_m=0.12)
        self.assertAlmostEqual(pre.x, 0.50)
        self.assertAlmostEqual(pre.y, 0.15)
        self.assertAlmostEqual(pre.z, 0.41)
        self.assertAlmostEqual(pre.qx, -0.70710678)
        self.assertAlmostEqual(pre.qy, 0.70710678)

    def test_validation_rejects_low_confidence_invalid_and_out_of_workspace(self) -> None:
        core = PickPlaceControllerCore(PickPlaceConfig(confidence_threshold=0.70))

        ok_low, _ = core.validate_camera_detection(_make_det(confidence=0.40))
        self.assertFalse(ok_low)

        ok_inv, _ = core.validate_camera_detection(_make_det(confidence=0.95, raw_valid=False))
        self.assertFalse(ok_inv)

        ok_good, _ = core.validate_camera_detection(_make_det(confidence=0.95, raw_valid=True))
        self.assertTrue(ok_good)

        ok_tf_none, _ = core.validate_transformed_pose(_make_det(), None, 'base_link')
        self.assertFalse(ok_tf_none)

        ok_ws_far, _ = core.validate_transformed_pose(
            _make_det(), PoseData(1.40, 0.0, 0.15, 1.0, 0.0, 0.0, 0.0), 'base_link'
        )
        self.assertFalse(ok_ws_far)

        ok_ws_good, _ = core.validate_transformed_pose(
            _make_det(), PoseData(0.50, 0.15, 0.15, 1.0, 0.0, 0.0, 0.0), 'base_link'
        )
        self.assertTrue(ok_ws_good)

    def test_grip_verification_retry_and_abort_never_lifts_empty(self) -> None:
        core = PickPlaceControllerCore(PickPlaceConfig(max_grasp_retries=1))

        # Attempt 1: GripperClosed=1, PartGripped=0 -> RETRY
        core.grasp_attempt = 1
        act1, _ = core.evaluate_grip_feedback(
            GripperFeedback(
                state='CLOSED',
                gripper_closed=1,
                part_gripped=0,
                mqtt_connected=True,
            )
        )
        self.assertEqual(act1, 'RETRY')

        # Attempt 2 (retry): still PartGripped=0 -> ABORT
        core.grasp_attempt = 2
        act2, _ = core.evaluate_grip_feedback(
            GripperFeedback(
                state='CLOSED',
                gripper_closed=1,
                part_gripped=0,
                mqtt_connected=True,
            )
        )
        self.assertEqual(act2, 'ABORT')

        # Attempt 2 with PartGripped=1 -> LIFT
        act_ok, _ = core.evaluate_grip_feedback(
            GripperFeedback(
                state='GRIP_VERIFIED',
                gripper_closed=1,
                part_gripped=1,
                mqtt_connected=True,
            )
        )
        self.assertEqual(act_ok, 'LIFT')

    def test_broker_disconnect_fails_safety_and_grip_eval(self) -> None:
        core = PickPlaceControllerCore(PickPlaceConfig())
        ok, _ = core.check_broker_safety(
            GripperFeedback(
                state='DISCONNECTED',
                gripper_closed=0,
                part_gripped=0,
                mqtt_connected=False,
            )
        )
        self.assertFalse(ok)

        act, _ = core.evaluate_grip_feedback(
            GripperFeedback(
                state='DISCONNECTED',
                gripper_closed=1,
                part_gripped=1,
                mqtt_connected=False,
            )
        )
        self.assertEqual(act, 'ABORT')
        core.abort('MQTT disconnected', error=True)
        self.assertEqual(core.state, PickPlaceState.ERROR)

    def test_configurable_retry_limits_and_arbitrary_poses(self) -> None:
        drop_b = PoseData(0.44, 0.22, 0.19, 1.0, 0.0, 0.0, 0.0)
        obj_b = PoseData(0.38, 0.18, 0.16, 0.0, 0.0, 0.0, 1.0)
        tool_grasp = compute_tool0_pose(obj_b, tcp_offset_z_m=0.14, vertical_offset_m=0.0)
        tool_place = compute_tool0_pose(drop_b, tcp_offset_z_m=0.14, vertical_offset_m=0.0)
        self.assertAlmostEqual(tool_grasp.x, 0.38)
        self.assertAlmostEqual(tool_grasp.y, 0.18)
        self.assertAlmostEqual(tool_place.x, 0.44)
        self.assertAlmostEqual(tool_place.y, 0.22)

        core0 = PickPlaceControllerCore(PickPlaceConfig(max_grasp_retries=0, place_pose=drop_b))
        core0.grasp_attempt = 1
        act0, _ = core0.evaluate_grip_feedback(
            GripperFeedback('CLOSED', gripper_closed=1, part_gripped=0, mqtt_connected=True)
        )
        self.assertEqual(act0, 'ABORT')

        core2 = PickPlaceControllerCore(PickPlaceConfig(max_grasp_retries=2, place_pose=drop_b))
        for attempt in (1, 2):
            core2.grasp_attempt = attempt
            act_r, _ = core2.evaluate_grip_feedback(
                GripperFeedback('CLOSED', gripper_closed=1, part_gripped=0, mqtt_connected=True)
            )
            self.assertEqual(act_r, 'RETRY')
        core2.grasp_attempt = 3
        act_done, _ = core2.evaluate_grip_feedback(
            GripperFeedback('CLOSED', gripper_closed=1, part_gripped=0, mqtt_connected=True)
        )
        self.assertEqual(act_done, 'ABORT')


if __name__ == '__main__':
    unittest.main()
