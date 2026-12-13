"""ROS 2 console status monitor producing clean operator HMI output."""

import json
import os
import sys
import threading
from typing import List, Optional, TextIO

import paho.mqtt.client as mqtt
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from ur5e_pick_place.console.console_formatter import (
    ConsoleMonitorState,
    format_startup_banner,
)
from ur5e_pick_place.gripper.gripper_iodd_node import TOPIC_MQTT_STATUS


class ConsoleMonitorNode(Node):
    """Subscribes to live ROS 2 + MQTT state and writes clean status lines."""

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__('console_monitor_node', parameter_overrides=parameter_overrides)
        self.declare_parameter('log_mode', os.environ.get('LOG_MODE', 'NORMAL'))
        self.declare_parameter('app_log_file', os.environ.get('APP_LOG_FILE', '/tmp/ur5e_system.log'))
        self.declare_parameter('mqtt_broker', os.environ.get('MQTT_BROKER', '127.0.0.1'))
        self.declare_parameter('mqtt_port', int(os.environ.get('MQTT_PORT', '1883')))
        self.declare_parameter('emit_banner', os.environ.get('HMI_SKIP_BANNER', '0') != '1')

        log_mode = str(self.get_parameter('log_mode').value)
        app_log_file = str(self.get_parameter('app_log_file').value)
        broker = str(self.get_parameter('mqtt_broker').value)
        port = int(self.get_parameter('mqtt_port').value)
        emit_banner = bool(self.get_parameter('emit_banner').value)

        self._console_file_path = os.environ.get('HMI_CONSOLE_LOG', '').strip()
        self._only_file = os.environ.get('HMI_CONSOLE_ONLY_FILE', '0') == '1'
        self._console_fp: Optional[TextIO] = None
        if self._console_file_path:
            self._console_fp = open(self._console_file_path, 'a', encoding='utf-8', buffering=1)

        self._lock = threading.Lock()
        self.state = ConsoleMonitorState(mqtt_endpoint=f'{broker}:{port}')

        if emit_banner:
            self._emit(format_startup_banner(log_mode=log_mode, log_file=app_log_file))

        self.create_subscription(Clock, '/clock', self._on_clock, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 10)
        self.create_subscription(String, '/vision/detection_status', self._on_vision, 10)
        self.create_subscription(String, '/gripper/state', self._on_gripper, 20)
        self.create_subscription(String, '/pick_place/state', self._on_pick_place, 20)
        self._graph_timer = self.create_timer(1.0, self._poll_graph)

        self._mqtt_client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=f'ur5e_console_monitor_{os.getpid()}',
        )
        self._mqtt_client.reconnect_delay_set(min_delay=1, max_delay=5)
        self._mqtt_client.on_connect = self._on_mqtt_connect
        self._mqtt_client.on_message = self._on_mqtt_message
        try:
            self._mqtt_client.connect_async(broker, port, keepalive=15)
            self._mqtt_client.loop_start()
        except Exception as exc:
            self._emit([f'[WARNING] Console MQTT observer init failed: {exc}'])

    def _emit(self, lines: List[str]) -> None:
        if not lines:
            return
        text = '\n'.join(lines) + '\n'
        with self._lock:
            if self._console_fp is not None:
                self._console_fp.write(text)
                self._console_fp.flush()
            if not self._only_file or self._console_fp is None:
                sys.stdout.write(text)
                sys.stdout.flush()

    def _poll_graph(self) -> None:
        try:
            names = {name for name, _ in self.get_node_names_and_namespaces()}
        except Exception:
            return
        with self._lock:
            lines: List[str] = []
            if 'web_ui_node' in names:
                lines.extend(self.state.mark_web_ui_ready())
        self._emit(lines)

    def _on_clock(self, _msg: Clock) -> None:
        with self._lock:
            lines = self.state.mark_gazebo_ready()
        self._emit(lines)

    def _on_joints(self, _msg: JointState) -> None:
        with self._lock:
            lines = self.state.mark_robot_ready()
        self._emit(lines)

    def _on_vision(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            lines = self.state.on_vision_status(payload)
        self._emit(lines)

    def _on_gripper(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            lines = self.state.on_gripper_state(payload)
        self._emit(lines)

    def _on_pick_place(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            lines = self.state.on_pick_place_state(payload)
        self._emit(lines)

    def _on_mqtt_connect(self, client, userdata, flags, reason_code, properties=None) -> None:
        if reason_code == 0:
            client.subscribe(TOPIC_MQTT_STATUS, qos=0)

    def _on_mqtt_message(self, client, userdata, msg) -> None:
        try:
            payload = json.loads(msg.payload.decode('utf-8'))
        except Exception:
            return
        if isinstance(payload, dict) and msg.topic == TOPIC_MQTT_STATUS:
            with self._lock:
                lines = self.state.on_mqtt_status(payload)
            self._emit(lines)

    def destroy_node(self) -> bool:
        try:
            self._mqtt_client.loop_stop()
            self._mqtt_client.disconnect()
        except Exception:
            pass
        with self._lock:
            if self._console_fp is not None:
                try:
                    self._console_fp.close()
                except Exception:
                    pass
                self._console_fp = None
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[ConsoleMonitorNode] = None
    try:
        node = ConsoleMonitorNode()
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
