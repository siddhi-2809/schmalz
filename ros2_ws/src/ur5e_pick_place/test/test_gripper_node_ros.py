"""ROS 2 + Mosquitto integration tests for gripper_iodd_node."""

import json
import os
import time

import pytest

rclpy = pytest.importorskip('rclpy')
mqtt = pytest.importorskip('paho.mqtt.client')
from pathlib import Path  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

from ur5e_pick_place.gripper.gripper_iodd_node import (  # noqa: E402
    GripperIODDNode,
    TOPIC_MQTT_CMD,
    TOPIC_MQTT_STATUS,
    TOPIC_PARAM_READ_REQ,
    TOPIC_PARAM_READ_RESP,
    TOPIC_PARAM_WRITE_REQ,
    TOPIC_PARAM_WRITE_RESP,
    TOPIC_PD_IN,
    TOPIC_PD_IN_EXT,
    TOPIC_PD_OUT,
)


FIXTURE_PATH = Path(__file__).parent / 'fixtures' / 'synthetic_iodd_fixture.xml'


def _spin_until(executor, predicate, timeout_sec: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_gripper_iodd_node_mqtt_and_ros_integration():
    broker = os.environ.get('MQTT_BROKER', '127.0.0.1')
    port = int(os.environ.get('MQTT_PORT', '1883'))

    rclpy.init(domain_id=43)
    node = GripperIODDNode(
        parameter_overrides=[
            Parameter('iodd_file', Parameter.Type.STRING, str(FIXTURE_PATH)),
            Parameter('simulation_mode', Parameter.Type.BOOL, True),
            Parameter('settling_delay_sec', Parameter.Type.DOUBLE, 0.15),
            Parameter('mqtt_client_id', Parameter.Type.STRING, f'test_gripper_{os.getpid()}'),
        ]
    )

    probe = rclpy.create_node('gripper_test_probe')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    latest_ros_state = {'data': None}
    probe.create_subscription(
        String,
        '/gripper/state',
        lambda m: latest_ros_state.__setitem__('data', json.loads(m.data)),
        10,
    )
    sim_part_pub = probe.create_publisher(Bool, '/gripper/sim_object_present', 10)

    mqtt_events = {
        'pd_in': None,
        'pd_out': None,
        'read_resp': None,
        'write_resp': None,
        'status': None,
        'connected': False,
    }
    test_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id='gripper_pytest_probe')

    def on_connect(client, userdata, flags, rc, props=None):
        if rc == 0:
            mqtt_events['connected'] = True
            client.subscribe([
                (TOPIC_PD_IN, 0),
                (TOPIC_PD_OUT, 0),
                (TOPIC_MQTT_STATUS, 1),
                (TOPIC_PARAM_READ_RESP, 1),
                (TOPIC_PARAM_WRITE_RESP, 1),
            ])

    def on_message(client, userdata, msg):
        data = json.loads(msg.payload.decode('utf-8'))
        if msg.topic == TOPIC_PD_IN:
            mqtt_events['pd_in'] = data
        elif msg.topic == TOPIC_PD_OUT:
            mqtt_events['pd_out'] = data
        elif msg.topic == TOPIC_MQTT_STATUS:
            mqtt_events['status'] = data
        elif msg.topic == TOPIC_PARAM_READ_RESP:
            mqtt_events['read_resp'] = data
        elif msg.topic == TOPIC_PARAM_WRITE_RESP:
            mqtt_events['write_resp'] = data

    test_client.on_connect = on_connect
    test_client.on_message = on_message
    test_client.connect(broker, port, keepalive=15)
    test_client.loop_start()

    try:
        # 1. Wait for both node & probe MQTT connection and cyclic telemetry
        assert _spin_until(
            executor,
            lambda: (
                mqtt_events['connected']
                and latest_ros_state['data'] is not None
                and latest_ros_state['data']['mqtt_connected'] is True
                and latest_ros_state['data']['iodd_loaded'] is True
                and mqtt_events['pd_in'] is not None
                and mqtt_events['pd_out'] is not None
            ),
            timeout_sec=8.0,
        ), 'Timed out waiting for Mosquitto connection and cyclic ProcessData'

        assert latest_ros_state['data']['state'] == 'IDLE'

        # 2. Malformed MQTT JSON handled gracefully without crashing node
        test_client.publish(TOPIC_MQTT_CMD, '{not-valid-json')
        assert _spin_until(
            executor,
            lambda: mqtt_events['status'] is not None
            and mqtt_events['status'].get('ok') is False,
        )

        # 3. CLOSE with part present -> GRIP_VERIFIED
        sim_part_pub.publish(Bool(data=True))
        test_client.publish(
            TOPIC_MQTT_CMD, json.dumps({'command': 'CLOSE', 'command_id': 'close-ok'})
        )
        assert _spin_until(
            executor,
            lambda: latest_ros_state['data']['state'] == 'GRIP_VERIFIED',
        )
        assert latest_ros_state['data']['gripper_closed'] == 1
        assert latest_ros_state['data']['part_gripped'] == 1

        # 4. OPEN -> IDLE, then CLOSE with part absent -> CLOSED (empty grasp)
        test_client.publish(
            TOPIC_MQTT_CMD, json.dumps({'command': 'OPEN', 'command_id': 'open-ok'})
        )
        assert _spin_until(
            executor,
            lambda: latest_ros_state['data']['state'] == 'IDLE',
        )
        sim_part_pub.publish(Bool(data=False))
        _spin_until(executor, lambda: node._core.sim_part_present is False, timeout_sec=1.0)
        test_client.publish(
            TOPIC_MQTT_CMD, json.dumps({'command': 'CLOSE', 'command_id': 'close-empty'})
        )
        assert _spin_until(
            executor,
            lambda: latest_ros_state['data']['state'] == 'CLOSED',
        )
        assert latest_ros_state['data']['gripper_closed'] == 1
        assert latest_ros_state['data']['part_gripped'] == 0

        # 5. Acyclic parameter read (64) and write (64 OK, 65 RO rejected)
        test_client.publish(
            TOPIC_PARAM_READ_REQ,
            json.dumps({'index': 64, 'subindex': 0, 'request_id': 'r-64'}),
        )
        assert _spin_until(
            executor,
            lambda: mqtt_events['read_resp'] is not None
            and mqtt_events['read_resp'].get('request_id') == 'r-64',
        )
        assert mqtt_events['read_resp']['ok'] is True
        assert mqtt_events['read_resp']['value'] == 50

        test_client.publish(
            TOPIC_PARAM_WRITE_REQ,
            json.dumps({'index': 65, 'subindex': 0, 'value': 99, 'request_id': 'w-65'}),
        )
        assert _spin_until(
            executor,
            lambda: mqtt_events['write_resp'] is not None
            and mqtt_events['write_resp'].get('request_id') == 'w-65',
        )
        assert mqtt_events['write_resp']['ok'] is False
        assert 'process_data_out_hex' in mqtt_events['pd_out']

        # 6. MQTT ProcessDataIn raw_hex decoding + unknown index / range rejections
        mqtt_events['pd_in'] = None
        test_client.publish(
            TOPIC_PD_IN_EXT,
            json.dumps({'raw_hex': '034b'}),
        )
        assert _spin_until(
            executor,
            lambda: latest_ros_state['data']['state'] == 'GRIP_VERIFIED',
        )
        assert latest_ros_state['data']['gripper_closed'] == 1
        assert latest_ros_state['data']['part_gripped'] == 1

        test_client.publish(
            TOPIC_PD_IN_EXT,
            json.dumps({'raw_hex': '0132'}),
        )
        assert _spin_until(
            executor,
            lambda: latest_ros_state['data']['state'] == 'CLOSED'
            and latest_ros_state['data']['part_gripped'] == 0,
        )

        # Out-of-range write on index 64 and unknown index read 999 rejected cleanly
        test_client.publish(
            TOPIC_PARAM_WRITE_REQ,
            json.dumps({'index': 64, 'subindex': 0, 'value': 150, 'request_id': 'w-64-bad'}),
        )
        assert _spin_until(
            executor,
            lambda: mqtt_events['write_resp'] is not None
            and mqtt_events['write_resp'].get('request_id') == 'w-64-bad',
        )
        assert mqtt_events['write_resp']['ok'] is False

        test_client.publish(
            TOPIC_PARAM_READ_REQ,
            json.dumps({'index': 999, 'subindex': 0, 'request_id': 'r-999'}),
        )
        assert _spin_until(
            executor,
            lambda: mqtt_events['read_resp'] is not None
            and mqtt_events['read_resp'].get('request_id') == 'r-999',
        )
        assert mqtt_events['read_resp']['ok'] is False

        # 7. Default IODD path resolution & vendor XML precedence over synthetic fixture
        import shutil
        import tempfile
        from ur5e_pick_place.gripper.gripper_iodd_node import _resolve_default_iodd_path

        path_sim, src_sim = _resolve_default_iodd_path(True)
        assert path_sim.endswith('synthetic_iodd_fixture.xml')
        assert src_sim == 'synthetic_fixture'
        path_strict, src_strict = _resolve_default_iodd_path(False)
        assert path_strict.endswith('TwoGrip-TG200-IODD1.1.xml')
        assert src_strict == 'none'

        with tempfile.TemporaryDirectory() as tmpdir:
            vendor_xml = Path(tmpdir) / 'TwoGrip-TG200-IODD1.1.xml'
            shutil.copyfile(FIXTURE_PATH, vendor_xml)
            resolved_p, resolved_src = _resolve_default_iodd_path(True, extra_search_dirs=[tmpdir])
            assert resolved_p == str(vendor_xml)
            assert resolved_src == 'vendor_iodd'
    finally:
        test_client.loop_stop()
        test_client.disconnect()
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
