"""Unit tests for GripperControllerCore state machine, parameters, and failure modes."""

from pathlib import Path
import unittest

from ur5e_pick_place.gripper.gripper_core import GripperControllerCore, GripperState
from ur5e_pick_place.gripper.iodd_parser import parse_iodd_file


FIXTURE_PATH = Path(__file__).parent / 'fixtures' / 'synthetic_iodd_fixture.xml'


class TestGripperCore(unittest.TestCase):
    """Tests OPEN/CLOSE, settling, empty grasp, RO rejection, conflicts, and disconnects."""

    def _make_sim_core(self) -> GripperControllerCore:
        core = GripperControllerCore(
            iodd_device=None,
            simulation_mode=True,
            settling_delay_sec=0.5,
            command_timeout_sec=2.0,
        )
        core.set_mqtt_connected(True)
        return core

    def test_strict_mode_without_iodd_blocks_operation(self) -> None:
        core = GripperControllerCore(iodd_device=None, simulation_mode=False)
        core.set_mqtt_connected(True)

        self.assertFalse(core.is_operational())
        self.assertEqual(core.state, GripperState.ERROR)
        res = core.handle_command('OPEN', now_sec=1.0)
        self.assertFalse(res.accepted)

    def test_open_close_grip_verified_and_cycle_counter(self) -> None:
        core = self._make_sim_core()
        self.assertEqual(core.state, GripperState.IDLE)

        res_close = core.handle_command('CLOSE', now_sec=1.0, command_id='cmd-1')
        self.assertTrue(res_close.accepted)
        self.assertEqual(core.state, GripperState.CLOSING)

        # Before settling delay, still CLOSING
        core.tick(1.2)
        self.assertEqual(core.state, GripperState.CLOSING)

        # After settling delay with part present -> GRIP_VERIFIED
        core.tick(1.6)
        self.assertEqual(core.state, GripperState.GRIP_VERIFIED)
        self.assertEqual(core.gripper_closed, 1)
        self.assertEqual(core.part_gripped, 1)

        ok, cycles, _ = core.read_parameter(65, 0)
        self.assertTrue(ok)
        self.assertEqual(cycles, 1)

        # Open back to IDLE
        res_open = core.handle_command('OPEN', now_sec=2.0, command_id='cmd-2')
        self.assertTrue(res_open.accepted)
        self.assertEqual(core.state, GripperState.OPENING)
        core.tick(2.6)
        self.assertEqual(core.state, GripperState.IDLE)
        self.assertEqual(core.gripper_closed, 0)
        self.assertEqual(core.part_gripped, 0)

    def test_empty_grasp_reports_closed_not_grip_verified(self) -> None:
        core = self._make_sim_core()
        core.sim_part_present = False

        core.handle_command('CLOSE', now_sec=0.0, command_id='empty-1')
        core.tick(0.6)

        self.assertEqual(core.state, GripperState.CLOSED)
        self.assertEqual(core.gripper_closed, 1)
        self.assertEqual(core.part_gripped, 0)

    def test_parameter_permissions_and_type_validation_with_synthetic_iodd(self) -> None:
        dev = parse_iodd_file(FIXTURE_PATH)
        core = GripperControllerCore(iodd_device=dev, simulation_mode=True)
        core.set_mqtt_connected(True)

        ok_read, default_force, _ = core.read_parameter(64, 0)
        self.assertTrue(ok_read)
        self.assertEqual(default_force, 50)

        ok_write, updated_force, _ = core.write_parameter(64, 0, 80)
        self.assertTrue(ok_write)
        self.assertEqual(updated_force, 80)

        # Out-of-range (synthetic fixture lowerValue=10, upperValue=100)
        ok_bad_range, _, reason_range = core.write_parameter(64, 0, 5)
        self.assertFalse(ok_bad_range)
        self.assertIn('lowerValue', reason_range)

        # Wrong type
        ok_bad_type, _, _ = core.write_parameter(64, 0, 'high')
        self.assertFalse(ok_bad_type)

        # Read-only CycleCounter rejection
        ok_ro, _, reason_ro = core.write_parameter(65, 0, 12)
        self.assertFalse(ok_ro)
        self.assertIn('read-only', reason_ro.lower())

    def test_conflicting_and_duplicate_commands_rejected(self) -> None:
        core = self._make_sim_core()
        core.handle_command('CLOSE', now_sec=1.0, command_id='c1')

        # Duplicate command_id while CLOSING
        dup = core.handle_command('CLOSE', now_sec=1.1, command_id='c1')
        self.assertFalse(dup.accepted)
        self.assertTrue(dup.duplicate)

        # Conflicting OPEN while CLOSING
        conflict = core.handle_command('OPEN', now_sec=1.1, command_id='c2')
        self.assertFalse(conflict.accepted)
        self.assertIn('Conflicting', conflict.reason)

        # Simultaneous open_cmd + close_cmd flags
        simul = core.handle_command(
            'OPEN', now_sec=1.2, command_id='c3', open_flag=True, close_flag=True
        )
        self.assertFalse(simul.accepted)

    def test_mqtt_disconnect_and_command_timeout(self) -> None:
        core = self._make_sim_core()
        core.set_mqtt_connected(False)
        self.assertEqual(core.state, GripperState.DISCONNECTED)

        res = core.handle_command('CLOSE', now_sec=1.0)
        self.assertFalse(res.accepted)

        core.set_mqtt_connected(True)
        self.assertEqual(core.state, GripperState.IDLE)

        core.handle_command('CLOSE', now_sec=10.0, command_id='timeout-1')
        core.tick(12.5)
        self.assertEqual(core.state, GripperState.ERROR)
        self.assertIn('timeout', core.last_error.lower())

    def test_dynamic_iodd_process_data_pack_and_raw_hex_unpack(self) -> None:
        dev = parse_iodd_file(FIXTURE_PATH)
        core = GripperControllerCore(
            iodd_device=dev,
            simulation_mode=True,
            iodd_source='synthetic_fixture',
        )
        core.set_mqtt_connected(True)
        self.assertTrue(core.iodd_loaded)
        self.assertEqual(core.mode, 'simulation_adapter')
        self.assertEqual(core.iodd_source, 'synthetic_fixture')

        core.write_parameter(64, 0, 75)
        core.handle_command('CLOSE', now_sec=0.0, command_id='pack-1')
        pd_out = core.build_process_data_out(0.1)
        self.assertEqual(pd_out['process_data_out_bits'], 16)
        self.assertEqual(pd_out['process_data_out_hex'], '024b')

        ok, msg = core.apply_external_process_data_in({'raw_hex': '034b'})
        self.assertTrue(ok, msg)
        self.assertEqual(core.state, GripperState.GRIP_VERIFIED)
        self.assertEqual(core.gripper_closed, 1)
        self.assertEqual(core.part_gripped, 1)


if __name__ == '__main__':
    unittest.main()
