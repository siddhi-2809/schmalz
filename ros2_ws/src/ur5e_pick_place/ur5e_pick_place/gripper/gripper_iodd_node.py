"""ROS 2 gripper node with dynamic IODD XML parsing and Mosquitto MQTT bridge."""

import json
import os
import threading
import time
from typing import Any, Dict, List, Optional

from ament_index_python.packages import get_package_share_directory
import paho.mqtt.client as mqtt
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool, String

from ur5e_pick_place.gripper.gripper_core import GripperControllerCore
from ur5e_pick_place.gripper.iodd_parser import IODDDevice, IODDValidationError, parse_iodd_file


TOPIC_PD_OUT = 'twogrip/process_data/out'
TOPIC_PD_IN = 'twogrip/process_data/in'
TOPIC_PD_IN_EXT = 'twogrip/process_data/in/external'
TOPIC_MQTT_CMD = 'twogrip/command'
TOPIC_MQTT_STATUS = 'twogrip/status'
TOPIC_PARAM_READ_REQ = 'twogrip/param/read/request'
TOPIC_PARAM_READ_RESP = 'twogrip/param/read/response'
TOPIC_PARAM_WRITE_REQ = 'twogrip/param/write/request'
TOPIC_PARAM_WRITE_RESP = 'twogrip/param/write/response'


def _resolve_default_iodd_path(
    simulation_mode: bool,
    extra_search_dirs: Optional[List[str]] = None,
) -> tuple[str, str]:
    """Resolve vendor IODD XML or explicit synthetic simulation fallback when enabled."""
    search_dirs: List[str] = list(extra_search_dirs or [])
    if not search_dirs:
        try:
            pkg_share = get_package_share_directory('ur5e_pick_place')
            search_dirs.append(os.path.join(pkg_share, 'config', 'iodd'))
        except Exception:
            pkg_share = ''

        src_iodd = '/ros2_ws/src/ur5e_pick_place/config/iodd'
        if os.path.isdir(src_iodd) and src_iodd not in search_dirs:
            search_dirs.insert(0, src_iodd)
    else:
        try:
            pkg_share = get_package_share_directory('ur5e_pick_place')
        except Exception:
            pkg_share = ''

    for directory in search_dirs:
        preferred = os.path.join(directory, 'TwoGrip-TG200-IODD1.1.xml')
        if os.path.isfile(preferred):
            return preferred, 'vendor_iodd'
        if os.path.isdir(directory):
            for fname in sorted(os.listdir(directory)):
                if fname.lower().endswith('.xml'):
                    return os.path.join(directory, fname), 'vendor_iodd'

    if simulation_mode:
        fixture_candidates = []
        if pkg_share:
            fixture_candidates.append(
                os.path.join(pkg_share, 'config', 'iodd', 'fixtures', 'synthetic_iodd_fixture.xml')
            )
        fixture_candidates.append(
            os.path.abspath(
                os.path.join(
                    os.path.dirname(__file__),
                    '..',
                    '..',
                    'test',
                    'fixtures',
                    'synthetic_iodd_fixture.xml',
                )
            )
        )
        for candidate in fixture_candidates:
            if os.path.isfile(candidate):
                return candidate, 'synthetic_fixture'

    expected = os.path.join(search_dirs[0], 'TwoGrip-TG200-IODD1.1.xml') if search_dirs else ''
    return expected, 'none'


class GripperIODDNode(Node):
    """Bridges ROS 2 gripper commands/status with Mosquitto MQTT and dynamic IODD logic."""

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__('gripper_iodd_node', parameter_overrides=parameter_overrides)
        self._lock = threading.RLock()
        self._shutting_down = False
        self._declare_parameters()

        simulation_mode = bool(self.get_parameter('simulation_mode').value)
        settling_delay = float(self.get_parameter('settling_delay_sec').value)
        command_timeout = float(self.get_parameter('command_timeout_sec').value)
        cyclic_rate = float(self.get_parameter('cyclic_rate_hz').value)
        if cyclic_rate <= 0.0:
            raise ValueError('cyclic_rate_hz must be > 0')

        iodd_path = str(self.get_parameter('iodd_file').value).strip()
        if iodd_path:
            iodd_source = 'synthetic_fixture' if 'synthetic_iodd_fixture' in iodd_path else 'vendor_iodd'
        else:
            iodd_path, iodd_source = _resolve_default_iodd_path(simulation_mode)

        iodd_device, load_error = self._try_load_iodd(iodd_path)
        self._core = GripperControllerCore(
            iodd_device=iodd_device,
            simulation_mode=simulation_mode,
            settling_delay_sec=settling_delay,
            command_timeout_sec=command_timeout,
            iodd_source=iodd_source if iodd_device is not None else 'none',
        )
        self._core.sim_part_present = bool(self.get_parameter('sim_part_present').value)
        self._core.force_empty_grasp = bool(self.get_parameter('force_empty_grasp').value)
        if load_error:
            if simulation_mode:
                self.get_logger().warning(
                    f'{load_error} Hardware-specific IODD operation is disabled; '
                    'running explicit simulation_adapter mode.'
                )
            else:
                self._core.last_error = load_error
                self.get_logger().error(
                    f'{load_error} Hardware operation disabled (simulation_mode=False).'
                )
        elif iodd_source == 'synthetic_fixture':
            self.get_logger().warning(
                f'TwoGrip-TG200-IODD1.1.xml absent; loaded synthetic test fixture ({iodd_path}) '
                'as dynamic-IODD simulation fallback (NOT vendor hardware data).'
            )
        else:
            self.get_logger().info(
                f'Loaded IODD XML for {iodd_device.device_name} '
                f'(vendorId={iodd_device.vendor_id}, deviceId={iodd_device.device_id}, '
                f'params={len(iodd_device.parameters)})'
            )

        # ROS 2 publishers & subscribers
        self.state_pub = self.create_publisher(String, '/gripper/state', 10)
        self.pd_in_pub = self.create_publisher(String, '/gripper/process_data_in', 10)
        self.param_resp_pub = self.create_publisher(String, '/gripper/param_response', 10)

        self.cmd_sub = self.create_subscription(
            String, '/gripper/command', self._on_ros_command, 10
        )
        self.param_read_sub = self.create_subscription(
            String, '/gripper/param_read', self._on_ros_param_read, 10
        )
        self.param_write_sub = self.create_subscription(
            String, '/gripper/param_write', self._on_ros_param_write, 10
        )
        self.sim_part_sub = self.create_subscription(
            Bool, '/gripper/sim_object_present', self._on_sim_part_present, 10
        )

        self.add_on_set_parameters_callback(self._on_parameters_changed)

        # Mosquitto MQTT client
        self._broker_host = str(self.get_parameter('mqtt_broker').value)
        self._broker_port = int(self.get_parameter('mqtt_port').value)
        client_id = str(self.get_parameter('mqtt_client_id').value)
        self._mqtt_client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=client_id,
        )
        self._mqtt_client.reconnect_delay_set(min_delay=1, max_delay=5)
        self._mqtt_client.on_connect = self._on_mqtt_connect
        self._mqtt_client.on_disconnect = self._on_mqtt_disconnect
        self._mqtt_client.on_message = self._on_mqtt_message
        self._connect_mqtt()

        self._timer = self.create_timer(1.0 / cyclic_rate, self._cyclic_step)

    def _declare_parameters(self) -> None:
        self.declare_parameter('iodd_file', '')
        self.declare_parameter('simulation_mode', False)
        self.declare_parameter('settling_delay_sec', 0.4)
        self.declare_parameter('command_timeout_sec', 3.0)
        self.declare_parameter('cyclic_rate_hz', 10.0)
        self.declare_parameter('sim_part_present', True)
        self.declare_parameter('force_empty_grasp', False)
        self.declare_parameter('mqtt_broker', os.environ.get('MQTT_BROKER', '127.0.0.1'))
        self.declare_parameter('mqtt_port', int(os.environ.get('MQTT_PORT', '1883')))
        self.declare_parameter('mqtt_client_id', 'ur5e_gripper_iodd_node')

    @staticmethod
    def _try_load_iodd(iodd_path: str) -> tuple[Optional[IODDDevice], str]:
        if not iodd_path:
            return None, 'No IODD XML path configured.'
        try:
            device = parse_iodd_file(iodd_path)
            return device, ''
        except FileNotFoundError:
            return None, f'IODD XML file not found at {iodd_path}.'
        except IODDValidationError as exc:
            return None, f'Invalid IODD XML ({iodd_path}): {exc}'

    def _connect_mqtt(self) -> None:
        try:
            self._mqtt_client.connect_async(self._broker_host, self._broker_port, keepalive=15)
            self._mqtt_client.loop_start()
        except Exception as exc:
            self.get_logger().error(
                f'Failed to initialize MQTT connection to '
                f'{self._broker_host}:{self._broker_port}: {exc}'
            )

    def _on_parameters_changed(self, params) -> SetParametersResult:
        with self._lock:
            for param in params:
                if param.name == 'sim_part_present':
                    self._core.sim_part_present = bool(param.value)
                elif param.name == 'force_empty_grasp':
                    self._core.force_empty_grasp = bool(param.value)
                elif param.name == 'settling_delay_sec':
                    val = float(param.value)
                    if val < 0.0:
                        return SetParametersResult(
                            successful=False, reason='settling_delay_sec must be >= 0'
                        )
                    self._core.settling_delay_sec = val
                elif param.name == 'command_timeout_sec':
                    val = float(param.value)
                    if val <= 0.0:
                        return SetParametersResult(
                            successful=False, reason='command_timeout_sec must be > 0'
                        )
                    self._core.command_timeout_sec = val
        return SetParametersResult(successful=True)

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        with self._lock:
            if reason_code == 0:
                self._core.set_mqtt_connected(True)
                client.subscribe([
                    (TOPIC_MQTT_CMD, 1),
                    (TOPIC_PARAM_READ_REQ, 1),
                    (TOPIC_PARAM_WRITE_REQ, 1),
                    (TOPIC_PD_IN_EXT, 0),
                ])
                self.get_logger().info(
                    f'Connected to Mosquitto broker at {self._broker_host}:{self._broker_port}'
                )
            else:
                self._core.set_mqtt_connected(False)
                self.get_logger().warning(
                    f'Mosquitto connection rejected (reason_code={reason_code})'
                )

    def _on_mqtt_disconnect(
        self, client, userdata, disconnect_flags, reason_code, properties=None
    ) -> None:
        with self._lock:
            self._core.set_mqtt_connected(False)
        if not self._shutting_down and rclpy.ok():
            self.get_logger().warning(
                f'Disconnected from Mosquitto broker (reason_code={reason_code})'
            )

    def _on_mqtt_message(self, client, userdata, msg) -> None:
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
        except Exception as exc:
            err = {'ok': False, 'error': f'Malformed JSON payload: {exc}', 'topic': msg.topic}
            self.get_logger().warning(f'MQTT malformed JSON on {msg.topic}: {exc}')
            self._publish_mqtt(TOPIC_MQTT_STATUS, err)
            return

        if not isinstance(payload, dict):
            err = {'ok': False, 'error': 'Payload must be a JSON object', 'topic': msg.topic}
            self.get_logger().warning(f'MQTT non-object payload on {msg.topic}')
            self._publish_mqtt(TOPIC_MQTT_STATUS, err)
            return

        if msg.topic == TOPIC_MQTT_CMD:
            self._handle_command_payload(payload)
        elif msg.topic == TOPIC_PARAM_READ_REQ:
            resp = self._handle_param_read_payload(payload)
            self._publish_mqtt(TOPIC_PARAM_READ_RESP, resp)
        elif msg.topic == TOPIC_PARAM_WRITE_REQ:
            resp = self._handle_param_write_payload(payload)
            self._publish_mqtt(TOPIC_PARAM_WRITE_RESP, resp)
        elif msg.topic == TOPIC_PD_IN_EXT:
            with self._lock:
                ok, reason = self._core.apply_external_process_data_in(payload)
            if not ok:
                self.get_logger().warning(f'Invalid external ProcessDataIn: {reason}')

    def _on_ros_command(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f'Malformed ROS /gripper/command JSON: {exc}')
            return
        if not isinstance(payload, dict):
            self.get_logger().warning('ROS /gripper/command payload must be a JSON object')
            return
        self._handle_command_payload(payload)

    def _on_ros_param_read(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            resp = {'ok': False, 'error': f'Malformed JSON: {exc}'}
        else:
            resp = (
                self._handle_param_read_payload(payload)
                if isinstance(payload, dict)
                else {'ok': False, 'error': 'Payload must be a JSON object'}
            )
        out = String()
        out.data = json.dumps(resp)
        self.param_resp_pub.publish(out)

    def _on_ros_param_write(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception as exc:
            resp = {'ok': False, 'error': f'Malformed JSON: {exc}'}
        else:
            resp = (
                self._handle_param_write_payload(payload)
                if isinstance(payload, dict)
                else {'ok': False, 'error': 'Payload must be a JSON object'}
            )
        out = String()
        out.data = json.dumps(resp)
        self.param_resp_pub.publish(out)

    def _on_sim_part_present(self, msg: Bool) -> None:
        with self._lock:
            self._core.sim_part_present = bool(msg.data)

    def _handle_command_payload(self, payload: Dict[str, Any]) -> None:
        cmd = payload.get('command')
        if not isinstance(cmd, str):
            err = {'ok': False, 'error': 'Command payload missing string "command" field'}
            self.get_logger().warning(err['error'])
            self._publish_mqtt(TOPIC_MQTT_STATUS, err)
            return

        command_id = payload.get('command_id')
        if command_id is not None and not isinstance(command_id, str):
            command_id = str(command_id)

        open_flag = payload.get('open_cmd')
        close_flag = payload.get('close_cmd')

        with self._lock:
            result = self._core.handle_command(
                command=cmd,
                now_sec=time.monotonic(),
                command_id=command_id,
                open_flag=bool(open_flag) if open_flag is not None else None,
                close_flag=bool(close_flag) if close_flag is not None else None,
            )
            status_payload = {
                'ok': result.accepted,
                'duplicate': result.duplicate,
                'reason': result.reason,
                'state': result.state.value,
                'command': cmd,
                'command_id': command_id,
            }
        self._publish_mqtt(TOPIC_MQTT_STATUS, status_payload)
        if not result.accepted and not result.duplicate:
            self.get_logger().warning(f'Gripper command rejected: {result.reason}')

    def _handle_param_read_payload(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        request_id = payload.get('request_id')
        index = payload.get('index')
        subindex = payload.get('subindex', 0)
        if isinstance(index, bool) or not isinstance(index, int) or isinstance(subindex, bool) or not isinstance(subindex, int):
            return {
                'ok': False,
                'request_id': request_id,
                'error': 'Parameter index and subindex must be integers',
            }
        with self._lock:
            ok, value, reason = self._core.read_parameter(index, subindex)
        return {
            'ok': ok,
            'request_id': request_id,
            'index': index,
            'subindex': subindex,
            'value': value,
            'reason': reason,
        }

    def _handle_param_write_payload(self, payload: Dict[str, Any]) -> Dict[str, Any]:
        request_id = payload.get('request_id')
        index = payload.get('index')
        subindex = payload.get('subindex', 0)
        if isinstance(index, bool) or not isinstance(index, int) or isinstance(subindex, bool) or not isinstance(subindex, int):
            return {
                'ok': False,
                'request_id': request_id,
                'error': 'Parameter index and subindex must be integers',
            }
        if 'value' not in payload:
            return {
                'ok': False,
                'request_id': request_id,
                'error': 'Missing "value" in parameter write request',
            }
        with self._lock:
            ok, value, reason = self._core.write_parameter(index, subindex, payload['value'])
        return {
            'ok': ok,
            'request_id': request_id,
            'index': index,
            'subindex': subindex,
            'value': value,
            'reason': reason,
        }

    def _publish_mqtt(self, topic: str, payload: Dict[str, Any]) -> None:
        if not self._core.mqtt_connected:
            return
        try:
            self._mqtt_client.publish(topic, json.dumps(payload), qos=0)
        except Exception as exc:
            self.get_logger().warning(f'Failed MQTT publish to {topic}: {exc}')

    def _cyclic_step(self) -> None:
        now = time.monotonic()
        with self._lock:
            self._core.tick(now)
            pd_in = self._core.build_process_data_in(now)
            pd_out = self._core.build_process_data_out(now)
            connected = self._core.mqtt_connected

        pd_in_json = json.dumps(pd_in)
        state_msg = String()
        state_msg.data = pd_in_json
        self.state_pub.publish(state_msg)

        pd_msg = String()
        pd_msg.data = pd_in_json
        self.pd_in_pub.publish(pd_msg)

        if connected:
            self._publish_mqtt(TOPIC_PD_OUT, pd_out)
            self._publish_mqtt(TOPIC_PD_IN, pd_in)

    def destroy_node(self) -> bool:
        self._shutting_down = True
        try:
            self._mqtt_client.loop_stop()
            self._mqtt_client.disconnect()
        except Exception:
            pass
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[GripperIODDNode] = None
    try:
        node = GripperIODDNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
