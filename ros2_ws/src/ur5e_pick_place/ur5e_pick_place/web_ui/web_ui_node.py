"""Lightweight ROS 2 + MQTT + HTTP/SSE Web UI dashboard node."""

import json
import os
from pathlib import Path
import threading
import time
import uuid
from typing import Any, Dict, List, Optional, Tuple

from ament_index_python.packages import get_package_share_directory
import paho.mqtt.client as mqtt
from rcl_interfaces.msg import Parameter as RosParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
import tf2_ros

from ur5e_pick_place.gripper.gripper_iodd_node import (
    TOPIC_MQTT_CMD,
    TOPIC_MQTT_STATUS,
    TOPIC_PARAM_READ_REQ,
    TOPIC_PARAM_READ_RESP,
    TOPIC_PARAM_WRITE_REQ,
    TOPIC_PARAM_WRITE_RESP,
    TOPIC_PD_OUT,
)
from ur5e_pick_place.web_ui.web_ui_core import (
    QuietThreadingHTTPServer,
    WebUIStateStore,
    make_request_handler,
)


def _resolve_static_dir() -> Path:
    src_dir = Path(__file__).resolve().parent.parent.parent / 'web_ui'
    if src_dir.is_dir():
        return src_dir
    try:
        pkg_share = Path(get_package_share_directory('ur5e_pick_place')) / 'web_ui'
        if pkg_share.is_dir():
            return pkg_share
    except Exception:
        pass
    return src_dir


class WebUINode(Node):
    """Serves live ROS 2 + Mosquitto telemetry and control actions over HTTP/SSE."""

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__('web_ui_node', parameter_overrides=parameter_overrides)
        self.declare_parameter('host', '0.0.0.0')
        self.declare_parameter('port', 8080)
        self.declare_parameter('mqtt_broker', os.environ.get('MQTT_BROKER', '127.0.0.1'))
        self.declare_parameter('mqtt_port', int(os.environ.get('MQTT_PORT', '1883')))
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('ee_frame_id', 'gripper_tcp')

        self._host = str(self.get_parameter('host').value)
        self._port = int(self.get_parameter('port').value)
        self._broker = str(self.get_parameter('mqtt_broker').value)
        self._mqtt_port = int(self.get_parameter('mqtt_port').value)
        self._base_frame = str(self.get_parameter('base_frame_id').value)
        self._ee_frame = str(self.get_parameter('ee_frame_id').value)

        self.store = WebUIStateStore()
        self._shutting_down = False
        self._static_dir = _resolve_static_dir()

        # TF2 for live gripper TCP pose
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._tf_timer = self.create_timer(0.2, self._poll_tcp_tf)

        # ROS 2 publishers / subscribers
        self.create_subscription(String, '/pick_place/state', self._on_pick_place, 20)
        self.create_subscription(String, '/gripper/state', self._on_gripper, 20)
        self.create_subscription(String, '/vision/detection_status', self._on_vision, 10)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20)
        self.create_subscription(Bool, '/gripper/sim_object_present', self._on_sim_part, 10)

        self.trigger_pub = self.create_publisher(String, '/pick_place/trigger', 10)
        self.estop_pub = self.create_publisher(Bool, '/pick_place/emergency_stop', 10)
        self.sim_part_pub = self.create_publisher(Bool, '/gripper/sim_object_present', 10)
        self.gripper_cmd_pub = self.create_publisher(String, '/gripper/command', 10)

        self.vision_param_cli = self.create_client(
            SetParameters, '/vision_publisher_node/set_parameters'
        )
        self.pick_place_param_cli = self.create_client(
            SetParameters, '/pick_place_node/set_parameters'
        )

        # MQTT bridge for ProcessDataOut hex + acyclic parameters
        self._mqtt_lock = threading.RLock()
        self._mqtt_connected = False
        self._pending_param_lock = threading.Lock()
        self._pending_param_waiters: Dict[str, Tuple[threading.Event, List[Dict[str, Any]]]] = {}
        self._mqtt_client = mqtt.Client(
            mqtt.CallbackAPIVersion.VERSION2,
            client_id=f'ur5e_web_ui_{os.getpid()}',
        )
        self._mqtt_client.reconnect_delay_set(min_delay=1, max_delay=5)
        self._mqtt_client.on_connect = self._on_mqtt_connect
        self._mqtt_client.on_disconnect = self._on_mqtt_disconnect
        self._mqtt_client.on_message = self._on_mqtt_message
        try:
            self._mqtt_client.connect_async(self._broker, self._mqtt_port, keepalive=15)
            self._mqtt_client.loop_start()
        except Exception as exc:
            self.get_logger().warning(f'Web UI MQTT connect failed: {exc}')

        # HTTP / SSE server
        actions = {
            '/api/pick_place/trigger': self._api_trigger_cycle,
            '/api/pick_place/emergency_stop': self._api_emergency_stop,
            '/api/pick_place/config': self._api_pick_place_config,
            '/api/gripper/command': self._api_gripper_command,
            '/api/gripper/sim_part': self._api_sim_part,
            '/api/gripper/param/read': self._api_param_read,
            '/api/gripper/param/write': self._api_param_write,
            '/api/vision/config': self._api_vision_config,
        }
        handler_cls = make_request_handler(self.store, self._static_dir, actions)
        self._http_server = QuietThreadingHTTPServer((self._host, self._port), handler_cls)
        self.actual_port = int(self._http_server.server_address[1])
        self._http_thread = threading.Thread(
            target=self._http_server.serve_forever, daemon=True
        )
        self._http_thread.start()
        self.get_logger().info(
            f'Web UI HMI listening on http://{self._host}:{self.actual_port} '
            f'(static_dir={self._static_dir})'
        )

    def _on_pick_place(self, msg: String) -> None:
        try:
            self.store.update_pick_place(json.loads(msg.data))
        except Exception:
            pass

    def _on_gripper(self, msg: String) -> None:
        try:
            self.store.update_gripper(json.loads(msg.data))
        except Exception:
            pass

    def _on_vision(self, msg: String) -> None:
        try:
            self.store.update_vision(json.loads(msg.data))
        except Exception:
            pass

    def _on_joints(self, msg: JointState) -> None:
        self.store.update_joints(list(msg.name), list(msg.position))

    def _on_sim_part(self, msg: Bool) -> None:
        with self.store._lock:
            self.store.sim_part_present = bool(msg.data)
            self.store._notify()

    def _poll_tcp_tf(self) -> None:
        try:
            if self.tf_buffer.can_transform(self._base_frame, self._ee_frame, Time()):
                tf = self.tf_buffer.lookup_transform(self._base_frame, self._ee_frame, Time())
                tr = tf.transform.translation
                self.store.update_tcp_pose(float(tr.x), float(tr.y), float(tr.z))
        except Exception:
            pass

    def _on_mqtt_connect(self, client, userdata, flags, rc, properties=None) -> None:
        with self._mqtt_lock:
            self._mqtt_connected = (rc == 0)
        if rc == 0:
            client.subscribe([
                (TOPIC_PD_OUT, 0),
                (TOPIC_MQTT_STATUS, 1),
                (TOPIC_PARAM_READ_RESP, 1),
                (TOPIC_PARAM_WRITE_RESP, 1),
            ])

    def _on_mqtt_disconnect(self, client, userdata, flags, rc, properties=None) -> None:
        with self._mqtt_lock:
            self._mqtt_connected = False

    def _on_mqtt_message(self, client, userdata, msg) -> None:
        try:
            data = json.loads(msg.payload.decode('utf-8'))
        except Exception:
            return
        if not isinstance(data, dict):
            return
        if msg.topic == TOPIC_PD_OUT:
            self.store.update_process_data_out(data)
        elif msg.topic == TOPIC_MQTT_STATUS:
            self.store.update_mqtt_status(data)
        elif msg.topic in (TOPIC_PARAM_READ_RESP, TOPIC_PARAM_WRITE_RESP):
            self.store.update_param_response(data)
            req_id = str(data.get('request_id', ''))
            with self._pending_param_lock:
                waiter = self._pending_param_waiters.get(req_id)
                if waiter is not None:
                    ev, holder = waiter
                    holder.append(data)
                    ev.set()

    def _call_set_params(
        self, client, params: List[RosParameterMsg], timeout_sec: float = 2.0
    ) -> Tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=1.0):
            return False, f'{client.srv_name} unavailable'
        fut = client.call_async(SetParameters.Request(parameters=params))
        deadline = time.monotonic() + timeout_sec
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return False, 'SetParameters service timed out'
        res = fut.result()
        for r in res.results:
            if not r.successful:
                return False, r.reason or 'Parameter update rejected'
        return True, 'OK'

    def _api_trigger_cycle(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        self.trigger_pub.publish(String(data='START'))
        self.store.record_event('hmi', 'info', 'Triggered pick-and-place START')
        return True, {'ok': True, 'message': 'START trigger published'}

    def _api_emergency_stop(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        self.estop_pub.publish(Bool(data=True))
        self.store.record_event('hmi', 'error', 'Emergency stop triggered from Web UI')
        return True, {'ok': True, 'message': 'Emergency stop published'}

    def _api_sim_part(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        if 'present' not in body or not isinstance(body['present'], bool):
            return False, {'ok': False, 'error': 'Expected boolean "present"'}
        present = bool(body['present'])
        self.sim_part_pub.publish(Bool(data=present))
        with self.store._lock:
            self.store.sim_part_present = present
        self.store.record_event('hmi', 'info', f'Set sim_object_present={present}')
        return True, {'ok': True, 'present': present}

    def _api_gripper_command(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        cmd = str(body.get('command', '')).strip().upper()
        if not cmd:
            return False, {'ok': False, 'error': 'Missing "command"'}
        payload: Dict[str, Any] = {
            'command': cmd,
            'command_id': f'ui-{uuid.uuid4().hex[:8]}',
        }
        if 'open_cmd' in body:
            payload['open_cmd'] = bool(body['open_cmd'])
        if 'close_cmd' in body:
            payload['close_cmd'] = bool(body['close_cmd'])

        with self._mqtt_lock:
            connected = self._mqtt_connected
        if connected:
            self._mqtt_client.publish(TOPIC_MQTT_CMD, json.dumps(payload), qos=1)
        else:
            self.gripper_cmd_pub.publish(String(data=json.dumps(payload)))
        return True, {'ok': True, 'sent': payload, 'transport': 'mqtt' if connected else 'ros'}

    def _mqtt_param_rpc(
        self, req_topic: str, payload: Dict[str, Any], timeout_sec: float = 2.0
    ) -> Tuple[bool, Dict[str, Any]]:
        with self._mqtt_lock:
            if not self._mqtt_connected:
                return False, {'ok': False, 'error': 'Web UI MQTT client disconnected'}
        req_id = f'ui-{uuid.uuid4().hex[:8]}'
        payload['request_id'] = req_id
        ev = threading.Event()
        holder: List[Dict[str, Any]] = []
        with self._pending_param_lock:
            self._pending_param_waiters[req_id] = (ev, holder)
        try:
            self._mqtt_client.publish(req_topic, json.dumps(payload), qos=1)
            if not ev.wait(timeout=timeout_sec):
                return False, {'ok': False, 'error': 'Timed out waiting for MQTT param response'}
            resp = holder[0]
            return bool(resp.get('ok', False)), resp
        finally:
            with self._pending_param_lock:
                self._pending_param_waiters.pop(req_id, None)

    def _api_param_read(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        idx = body.get('index')
        sub = body.get('subindex', 0)
        if isinstance(idx, bool) or not isinstance(idx, int) or isinstance(sub, bool) or not isinstance(sub, int):
            return False, {'ok': False, 'error': 'index and subindex must be integers'}
        return self._mqtt_param_rpc(TOPIC_PARAM_READ_REQ, {'index': idx, 'subindex': sub})

    def _api_param_write(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        idx = body.get('index')
        sub = body.get('subindex', 0)
        if isinstance(idx, bool) or not isinstance(idx, int) or isinstance(sub, bool) or not isinstance(sub, int):
            return False, {'ok': False, 'error': 'index and subindex must be integers'}
        if 'value' not in body:
            return False, {'ok': False, 'error': 'Missing "value"'}
        return self._mqtt_param_rpc(
            TOPIC_PARAM_WRITE_REQ,
            {'index': idx, 'subindex': sub, 'value': body['value']},
        )

    def _api_vision_config(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        params: List[RosParameterMsg] = []
        if 'scenario' in body:
            params.append(RosParameterMsg(
                name='scenario',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_STRING,
                    string_value=str(body['scenario']),
                ),
            ))
        if 'confidence_threshold' in body:
            params.append(RosParameterMsg(
                name='confidence_threshold',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=float(body['confidence_threshold']),
                ),
            ))
        if not params:
            return False, {'ok': False, 'error': 'No vision parameters supplied'}
        ok, reason = self._call_set_params(self.vision_param_cli, params)
        if ok:
            with self.store._lock:
                if 'scenario' in body:
                    self.store.vision['scenario'] = str(body['scenario'])
                if 'confidence_threshold' in body:
                    self.store.vision['confidence_threshold'] = float(body['confidence_threshold'])
            self.store.record_event('hmi', 'info', f'Updated vision params: {body}')
        return ok, {'ok': ok, 'reason': reason}

    def _api_pick_place_config(self, body: Dict[str, Any]) -> Tuple[bool, Dict[str, Any]]:
        params: List[RosParameterMsg] = []
        for axis in ('x', 'y', 'z'):
            if axis in body:
                params.append(RosParameterMsg(
                    name=f'place_pose.{axis}',
                    value=ParameterValue(
                        type=ParameterType.PARAMETER_DOUBLE,
                        double_value=float(body[axis]),
                    ),
                ))
        if 'max_grasp_retries' in body:
            params.append(RosParameterMsg(
                name='max_grasp_retries',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_INTEGER,
                    integer_value=int(body['max_grasp_retries']),
                ),
            ))
        if not params:
            return False, {'ok': False, 'error': 'No pick_place parameters supplied'}
        ok, reason = self._call_set_params(self.pick_place_param_cli, params)
        if ok:
            with self.store._lock:
                for axis in ('x', 'y', 'z'):
                    if axis in body:
                        self.store.place_pose[axis] = float(body[axis])
                if 'max_grasp_retries' in body:
                    self.store.max_grasp_retries = int(body['max_grasp_retries'])
            self.store.record_event('hmi', 'info', f'Updated pick_place params: {body}')
        return ok, {'ok': ok, 'reason': reason}

    def destroy_node(self) -> bool:
        self._shutting_down = True
        try:
            self._http_server.shutdown()
            self._http_server.server_close()
        except Exception:
            pass
        try:
            self._mqtt_client.loop_stop()
            self._mqtt_client.disconnect()
        except Exception:
            pass
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[WebUINode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = WebUINode()
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
