"""Unit tests validating workcell URDF/Xacro, Gazebo SDF world, and YAML configs."""

from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import yaml


PKG_ROOT = Path(__file__).resolve().parent.parent


class TestWorkcellAssets(unittest.TestCase):
    """Validates simulation world, URDF/Xacro, and configuration files."""

    def test_gazebo_workcell_sdf_contains_required_models(self) -> None:
        sdf_path = PKG_ROOT / 'worlds' / 'pick_place_workcell.sdf'
        self.assertTrue(sdf_path.is_file())
        tree = ET.parse(str(sdf_path))
        root = tree.getroot()
        self.assertEqual(root.tag, 'sdf')

        model_names = {m.attrib.get('name') for m in root.findall('.//model')}
        for expected in (
            'ground_plane',
            'workbench',
            'place_zone',
            'workpiece_01',
            'workpiece_02',
            'workpiece_out_of_ws',
        ):
            self.assertIn(expected, model_names)

    def test_ur5e_workcell_xacro_defines_tcp_and_camera_frames(self) -> None:
        xacro_path = PKG_ROOT / 'urdf' / 'ur5e_workcell.urdf.xacro'
        self.assertTrue(xacro_path.is_file())
        tree = ET.parse(str(xacro_path))
        root = tree.getroot()
        link_names = {l.attrib.get('name') for l in root.findall('.//link')}
        for expected in (
            'gripper_base_link',
            'gripper_tcp',
            'camera_link',
            'camera_color_optical_frame',
        ):
            self.assertIn(expected, link_names)

    def test_yaml_param_files_valid(self) -> None:
        for fname, node_key in (
            ('vision_params.yaml', 'vision_publisher_node'),
            ('gripper_params.yaml', 'gripper_iodd_node'),
            ('pick_place_params.yaml', 'pick_place_node'),
        ):
            path = PKG_ROOT / 'config' / fname
            with open(path, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)
            self.assertIn(node_key, data)
            self.assertIn('ros__parameters', data[node_key])

    def test_iodd_directory_exists_without_fabricated_twogrip_xml(self) -> None:
        iodd_dir = PKG_ROOT / 'config' / 'iodd'
        self.assertTrue(iodd_dir.is_dir())
        self.assertFalse((iodd_dir / 'TwoGrip-TG200-IODD1.1.xml').exists())

    def test_web_ui_static_assets_present(self) -> None:
        web_dir = PKG_ROOT / 'web_ui'
        for fname in ('index.html', 'style.css', 'app.js'):
            self.assertTrue((web_dir / fname).is_file(), f'Missing web_ui/{fname}')


if __name__ == '__main__':
    unittest.main()
