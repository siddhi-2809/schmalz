"""Unit tests for dynamic IODD 1.1 XML parsing and validation."""

from pathlib import Path
import tempfile
import unittest

from ur5e_pick_place.gripper.iodd_parser import IODDValidationError, parse_iodd_file


FIXTURE_PATH = Path(__file__).parent / 'fixtures' / 'synthetic_iodd_fixture.xml'


class TestIODDParser(unittest.TestCase):
    """Tests dynamic XML parsing without hardcoded bit offsets or parameter layouts."""

    def test_parse_synthetic_iodd_fixture(self) -> None:
        dev = parse_iodd_file(FIXTURE_PATH)

        self.assertEqual(dev.vendor_id, '9999')
        self.assertEqual(dev.device_id, '999001')
        self.assertEqual(dev.device_name, 'Synthetic Test Gripper Fixture')

        force = dev.get_parameter(64, 0)
        self.assertIsNotNone(force)
        self.assertEqual(force.name, 'GrippingForce')
        self.assertEqual(force.access_rights, 'rw')
        self.assertEqual(force.default_value, 50)
        self.assertEqual(force.data_type.lower_value, 10.0)
        self.assertEqual(force.data_type.upper_value, 100.0)

        cycle = dev.get_parameter(65, 0)
        self.assertIsNotNone(cycle)
        self.assertEqual(cycle.name, 'CycleCounter')
        self.assertEqual(cycle.access_rights, 'ro')
        self.assertEqual(cycle.default_value, 0)

        sub1 = dev.get_parameter(70, 1)
        sub2 = dev.get_parameter(70, 2)
        self.assertIsNotNone(sub1)
        self.assertIsNotNone(sub2)
        self.assertEqual(sub1.default_value, True)
        self.assertEqual(sub2.default_value, 25)

    def test_dynamic_process_data_pack_and_unpack(self) -> None:
        dev = parse_iodd_file(FIXTURE_PATH)

        packed = dev.pack_process_data_out({
            'OpenCmd': False,
            'CloseCmd': True,
            'TargetForce': 75,
        })
        self.assertEqual(packed, bytes([0x02, 75]))

        unpacked = dev.unpack_process_data_in(bytes([0x03, 60]))
        self.assertTrue(unpacked['GripperClosed'])
        self.assertTrue(unpacked['PartGripped'])
        self.assertEqual(unpacked['ForceFeedback'], 60)

    def test_missing_iodd_file_raises(self) -> None:
        with self.assertRaises(FileNotFoundError):
            parse_iodd_file(FIXTURE_PATH.parent / 'does_not_exist.xml')

    def test_malformed_or_invalid_xml_rejected(self) -> None:
        with tempfile.NamedTemporaryFile('w', suffix='.xml', delete=False) as tmp:
            tmp.write('<NotIODevice><Broken/></NotIODevice>')
            bad_path = Path(tmp.name)
        try:
            with self.assertRaises(IODDValidationError):
                parse_iodd_file(bad_path)
        finally:
            bad_path.unlink(missing_ok=True)


if __name__ == '__main__':
    unittest.main()
