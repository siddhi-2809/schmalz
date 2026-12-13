"""ROS 2 integration tests for vision_publisher_node (requires rclpy environment)."""

import json
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import PoseArray, PoseStamped  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from vision_msgs.msg import Detection3DArray  # noqa: E402

from ur5e_pick_place.vision.vision_publisher_node import VisionPublisherNode  # noqa: E402


def _spin_until(node, executor, predicate, timeout_sec: float = 5.0) -> bool:
    deadline = time.monotonic() + timeout_sec
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
        if predicate():
            return True
    return False


def test_vision_publisher_node_tf_and_scenarios():
    rclpy.init(domain_id=42)
    node = VisionPublisherNode()
    probe = rclpy.create_node('vision_test_probe')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(probe)

    received = {'detections': None, 'candidate': None, 'poses': None, 'status': None}

    probe.create_subscription(
        Detection3DArray,
        '/vision/detections',
        lambda m: received.__setitem__('detections', m),
        10,
    )
    probe.create_subscription(
        PoseStamped,
        '/vision/candidate_pose',
        lambda m: received.__setitem__('candidate', m),
        10,
    )
    probe.create_subscription(
        PoseArray,
        '/vision/candidate_poses',
        lambda m: received.__setitem__('poses', m),
        10,
    )
    probe.create_subscription(
        String,
        '/vision/detection_status',
        lambda m: received.__setitem__('status', json.loads(m.data)),
        10,
    )

    try:
        ok = _spin_until(
            node,
            executor,
            lambda: all(received[k] is not None for k in received),
        )
        assert ok, 'Timed out waiting for vision_publisher_node topics'

        assert received['detections'].header.frame_id == 'camera_color_optical_frame'
        assert len(received['detections'].detections) == 4

        # Check TF2 transformed pose in base_link for obj_valid_01:
        # camera (0.00, -0.15, 0.95) -> base (0.50, 0.15, 0.15)
        cand = received['candidate']
        assert cand.header.frame_id == 'base_link'
        assert cand.pose.position.x == pytest.approx(0.50, abs=1e-4)
        assert cand.pose.position.y == pytest.approx(0.15, abs=1e-4)
        assert cand.pose.position.z == pytest.approx(0.15, abs=1e-4)
        assert len(received['poses'].poses) == 1

        statuses = {
            d['object_id']: d['validity_status']
            for d in received['status']['detections']
        }
        assert statuses['obj_valid_01'] == 'VALID'
        assert statuses['obj_low_conf_02'] == 'LOW_CONFIDENCE'
        assert statuses['obj_invalid_03'] == 'INVALID_DETECTION'
        assert statuses['obj_out_of_ws_04'] == 'OUT_OF_WORKSPACE'

        # Switch to low_confidence scenario and raise threshold verification
        received['candidate'] = None
        received['status'] = None
        node.set_parameters([Parameter('scenario', Parameter.Type.STRING, 'low_confidence')])

        ok_low = _spin_until(
            node,
            executor,
            lambda: received['status'] is not None
            and received['status']['scenario'] == 'low_confidence',
        )
        assert ok_low
        assert received['candidate'] is None
        assert received['status']['detections'][0]['validity_status'] == 'LOW_CONFIDENCE'

        # Verify live confidence_threshold change rejects valid detection when threshold > 0.95
        received['candidate'] = None
        received['status'] = None
        node.set_parameters([
            Parameter('scenario', Parameter.Type.STRING, 'valid'),
            Parameter('confidence_threshold', Parameter.Type.DOUBLE, 0.96),
        ])

        ok_thresh = _spin_until(
            node,
            executor,
            lambda: received['status'] is not None
            and received['status']['scenario'] == 'valid'
            and received['status']['confidence_threshold'] == pytest.approx(0.96),
        )
        assert ok_thresh
        assert received['candidate'] is None
        assert received['status']['detections'][0]['validity_status'] == 'LOW_CONFIDENCE'
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
