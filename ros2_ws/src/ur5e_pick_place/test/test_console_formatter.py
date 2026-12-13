"""Unit tests for ConsoleMonitorState HMI formatting and edge-case reporting."""

import unittest

from ur5e_pick_place.console.console_formatter import (
    ConsoleMonitorState,
    STAGE_LABELS,
    format_startup_banner,
)


class TestConsoleFormatter(unittest.TestCase):
    """Tests startup banner, stage mapping, counters, and real-event edge cases."""

    def test_startup_banner_and_readiness_order(self) -> None:
        banner = '\n'.join(format_startup_banner(log_mode='NORMAL'))
        self.assertIn('UR5e PICK AND PLACE APPLICATION', banner)
        self.assertIn('[INFO]', banner)

        st = ConsoleMonitorState()
        out = []
        out.extend(st.mark_gazebo_ready())
        out.extend(st.mark_robot_ready())
        out.extend(st.mark_web_ui_ready())
        out.extend(st.on_vision_status({'scenario': 'all', 'confidence_threshold': 0.70, 'detections': []}))
        out.extend(st.on_gripper_state({
            'state': 'IDLE',
            'gripper_closed': 0,
            'part_gripped': 0,
            'mqtt_connected': True,
            'iodd_source': 'synthetic_fixture',
            'mode': 'simulation_adapter',
            'iodd_loaded': True,
        }))
        out.extend(st.on_pick_place_state({'state': 'HOME', 'reason': 'Start', 'grasp_attempt': 0}))
        joined = '\n'.join(out)
        for marker in (
            'Gazebo Simulation',
            'UR5e Robot',
            'Web UI Dashboard',
            'Vision Publisher',
            'IODD Gripper Node',
            'MQTT Broker',
            'Pick & Place Node',
            'SYSTEM READY',
            'synthetic_fixture',
        ):
            self.assertIn(marker, joined)

    def test_stage_progression_retry_success_and_safe_abort(self) -> None:
        st = ConsoleMonitorState()
        vis_lines = st.on_vision_status({
            'scenario': 'all',
            'confidence_threshold': 0.70,
            'detections': [
                {'object_id': 'obj_valid_01', 'confidence': 0.95, 'validity_status': 'VALID'},
                {'object_id': 'obj_low_02', 'confidence': 0.42, 'validity_status': 'LOW_CONFIDENCE'},
                {'object_id': 'obj_far_03', 'confidence': 0.92, 'validity_status': 'OUT_OF_WORKSPACE'},
            ],
        })
        vis_text = '\n'.join(vis_lines)
        self.assertIn('Low-Confidence Detection', vis_text)
        self.assertIn('Out-of-Reach Object', vis_text)

        # Duplicate cyclic vision status should not spam repeated edge-case warnings
        self.assertEqual(
            st.on_vision_status({
                'scenario': 'all',
                'confidence_threshold': 0.70,
                'detections': [
                    {'object_id': 'obj_low_02', 'confidence': 0.42, 'validity_status': 'LOW_CONFIDENCE'},
                ],
            }),
            [],
        )

        # Retry succeeds on attempt 2 -> COMPLETED
        retry_lines = st.on_pick_place_state({
            'state': 'RETRY_GRASP',
            'reason': 'GripperClosed=1, PartGripped=0',
            'object_id': 'obj_valid_01',
            'grasp_attempt': 1,
        })
        self.assertIn('Missed Grasp', '\n'.join(retry_lines))
        self.assertIn('Retry Started', '\n'.join(retry_lines))

        lift_lines = st.on_pick_place_state({
            'state': 'LIFT_OBJECT',
            'reason': 'Lifting grasped object',
            'object_id': 'obj_valid_01',
            'grasp_attempt': 2,
        })
        self.assertIn('Retry Successful', '\n'.join(lift_lines))
        self.assertIn(STAGE_LABELS['LIFT_OBJECT'], '\n'.join(lift_lines))

        done_lines = st.on_pick_place_state({
            'state': 'COMPLETED',
            'reason': 'Done',
            'object_id': 'obj_valid_01',
            'grasp_attempt': 2,
        })
        self.assertIn('[SUCCESS]', '\n'.join(done_lines))
        self.assertEqual(st.successful_cycles, 1)
        self.assertEqual(st.failed_cycles, 0)

        # Persistent failure -> Safe Abort increments failed_cycles
        abort_lines = st.on_pick_place_state({
            'state': 'ABORTED',
            'reason': 'Grasp retry failed (GripperClosed=1, PartGripped=0)',
            'object_id': 'obj_valid_01',
            'grasp_attempt': 2,
        })
        self.assertIn('Safe Abort', '\n'.join(abort_lines))
        self.assertEqual(st.failed_cycles, 1)

        # Conflicting MQTT command warning
        conflict_lines = st.on_mqtt_status({
            'ok': False,
            'duplicate': False,
            'reason': 'Conflicting open and close commands received simultaneously',
        })
        self.assertIn('Conflicting Commands', '\n'.join(conflict_lines))


if __name__ == '__main__':
    unittest.main()
