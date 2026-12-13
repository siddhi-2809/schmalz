"""ROS 2 integration tests for pick_place_node covering nominal, retry, and failure paths."""

import json
import os
from pathlib import Path
import threading
import time

import pytest

rclpy = pytest.importorskip('rclpy')
from moveit_msgs.action import MoveGroup  # noqa: E402
from moveit_msgs.msg import MoveItErrorCodes  # noqa: E402
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose  # noqa: E402

from ur5e_pick_place.gripper.gripper_iodd_node import GripperIODDNode  # noqa: E402
from ur5e_pick_place.pick_place.pick_place_node import HOME_JOINT_POSITIONS, PickPlaceNode, UR5E_JOINTS  # noqa: E402
from ur5e_pick_place.vision.vision_publisher_node import VisionPublisherNode  # noqa: E402


FIXTURE_PATH = Path(__file__).parent / 'fixtures' / 'synthetic_iodd_fixture.xml'


class _MockMoveItHarness(Node):
    """Lightweight MoveIt 2 action/IK stub for isolated pick_place_node failure testing."""

    def __init__(self) -> None:
        super().__init__('mock_moveit_harness')
        self.ik_should_fail = False
        self.motion_should_fail = False
        self.motion_delay_sec = 0.02
        self.recorded_ik_poses = []

        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self._js_timer = self.create_timer(0.05, self._pub_joints)

        self.create_service(GetPositionIK, '/compute_ik', self._handle_ik)
        self.create_service(ApplyPlanningScene, '/apply_planning_scene', self._handle_scene)
        self._move_srv = ActionServer(
            self,
            MoveGroup,
            '/move_action',
            execute_callback=self._execute_move,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
        )

    def _pub_joints(self) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(UR5E_JOINTS)
        msg.position = list(HOME_JOINT_POSITIONS)
        self.joint_pub.publish(msg)

    def _handle_scene(self, request, response):
        response.success = True
        return response

    def _handle_ik(self, request, response):
        pos = request.ik_request.pose_stamped.pose.position
        self.recorded_ik_poses.append((round(pos.x, 4), round(pos.y, 4), round(pos.z, 4)))
        if self.ik_should_fail:
            response.error_code.val = MoveItErrorCodes.NO_IK_SOLUTION
            return response
        response.error_code.val = MoveItErrorCodes.SUCCESS
        response.solution.joint_state.name = list(UR5E_JOINTS)
        response.solution.joint_state.position = list(HOME_JOINT_POSITIONS)
        return response

    def _execute_move(self, goal_handle):
        time.sleep(self.motion_delay_sec)
        result = MoveGroup.Result()
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            result.error_code.val = MoveItErrorCodes.PREEMPTED
            return result
        if self.motion_should_fail:
            goal_handle.abort()
            result.error_code.val = MoveItErrorCodes.PLANNING_FAILED
            return result
        goal_handle.succeed()
        result.error_code.val = MoveItErrorCodes.SUCCESS
        return result


def _run_stack_test(callback):
    if not rclpy.ok():
        rclpy.init(domain_id=44)
    vision = None
    gripper = None
    moveit = None
    pick_place = None
    probe = None
    executor = None
    spin_stop = threading.Event()
    spin_thread = None

    try:
        vision = VisionPublisherNode()
        gripper = GripperIODDNode(
            parameter_overrides=[
                Parameter('iodd_file', Parameter.Type.STRING, str(FIXTURE_PATH)),
                Parameter('simulation_mode', Parameter.Type.BOOL, True),
                Parameter('settling_delay_sec', Parameter.Type.DOUBLE, 0.08),
                Parameter('cyclic_rate_hz', Parameter.Type.DOUBLE, 25.0),
                Parameter('mqtt_client_id', Parameter.Type.STRING, f'test_pp_gripper_{os.getpid()}'),
            ]
        )
        moveit = _MockMoveItHarness()
        pick_place = PickPlaceNode(
            parameter_overrides=[
                Parameter('auto_start', Parameter.Type.BOOL, False),
                Parameter('settling_delay_sec', Parameter.Type.DOUBLE, 0.12),
                Parameter('gripper_timeout_sec', Parameter.Type.DOUBLE, 2.5),
                Parameter('motion_timeout_sec', Parameter.Type.DOUBLE, 3.0),
                Parameter('max_grasp_retries', Parameter.Type.INTEGER, 1),
                Parameter('wait_for_controller', Parameter.Type.BOOL, False),
            ]
        )

        probe = rclpy.create_node('pick_place_test_probe')
        states = []
        probe.create_subscription(
            String,
            '/pick_place/state',
            lambda m: states.append(json.loads(m.data)['state']),
            50,
        )
        estop_pub = probe.create_publisher(Bool, '/pick_place/emergency_stop', 10)
        det_pub = probe.create_publisher(Detection3DArray, '/vision/detections', 10)

        executor = MultiThreadedExecutor(num_threads=4)
        for n in (vision, gripper, moveit, pick_place, probe):
            executor.add_node(n)

        spin_thread = threading.Thread(
            target=lambda: _spin_loop(executor, spin_stop), daemon=True
        )
        spin_thread.start()

        # Wait for Mosquitto connection in gripper_iodd_node
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not gripper._core.mqtt_connected:
            time.sleep(0.05)
        assert gripper._core.mqtt_connected, 'Mosquitto broker did not connect'
        callback(vision, gripper, moveit, pick_place, states, estop_pub, det_pub)
    finally:
        spin_stop.set()
        if spin_thread is not None:
            spin_thread.join(timeout=2.0)
        if executor is not None:
            executor.shutdown()
        for n in (pick_place, moveit, gripper, vision, probe):
            if n is not None:
                n.destroy_node()
        rclpy.try_shutdown()


def _spin_loop(executor, stop_event: threading.Event) -> None:
    while not stop_event.is_set() and rclpy.ok():
        executor.spin_once(timeout_sec=0.05)


def _wait_state(states: list, target: str, timeout: float = 1.5) -> None:
    """Wait briefly for async /pick_place/state subscriber delivery."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline and target not in states:
        time.sleep(0.02)


def test_pick_place_nominal_retry_and_failures():
    def scenario(vision, gripper, moveit, pick_place, states, estop_pub, det_pub):
        # 1. Nominal full 15-step cycle (Object A default, Drop A default)
        moveit.recorded_ik_poses.clear()
        assert pick_place.run_pick_place_cycle() is True
        _wait_state(states, 'COMPLETED')
        assert 'HOME' in states
        assert 'CHECK_REACHABILITY' in states
        assert 'LIFT_OBJECT' in states
        assert 'MOVE_TO_PLACE' in states
        assert 'COMPLETED' in states
        assert (0.5, 0.15, 0.41) in moveit.recorded_ik_poses
        assert (0.35, -0.35, 0.3) in moveit.recorded_ik_poses

        # 2. Failed grasp on attempt 1 -> RETRY_GRASP -> succeeds on attempt 2
        states.clear()
        pick_place._core.reset()
        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, False)])

        def restore_part_on_retry():
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                if 'RETRY_GRASP' in states:
                    gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, True)])
                    return
                time.sleep(0.02)

        t = threading.Thread(target=restore_part_on_retry, daemon=True)
        t.start()
        assert pick_place.run_pick_place_cycle() is True
        t.join(timeout=2.0)
        _wait_state(states, 'COMPLETED')
        assert 'RETRY_GRASP' in states
        assert 'COMPLETED' in states

        # 3. Persistent empty grasp -> retry fails -> ABORTED without LIFT or MOVE_TO_PLACE
        states.clear()
        pick_place._core.reset()
        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, False)])
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ABORTED')
        assert 'RETRY_GRASP' in states
        assert 'ABORTED' in states
        assert 'LIFT_OBJECT' not in states
        assert 'MOVE_TO_PLACE' not in states
        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, True)])

        # 4. Low-confidence vision rejection
        states.clear()
        pick_place._core.reset()
        vision.set_parameters([Parameter('scenario', Parameter.Type.STRING, 'low_confidence')])
        time.sleep(0.6)
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ABORTED')
        assert 'ABORTED' in states
        vision.set_parameters([Parameter('scenario', Parameter.Type.STRING, 'all')])
        time.sleep(0.6)

        # 5. Unreachable target (IK failure)
        states.clear()
        pick_place._core.reset()
        moveit.ik_should_fail = True
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ABORTED')
        assert 'CHECK_REACHABILITY' in states
        assert 'ABORTED' in states
        moveit.ik_should_fail = False

        # 6. Motion planning failure
        states.clear()
        pick_place._core.reset()
        moveit.motion_should_fail = True
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ERROR')
        assert 'ERROR' in states
        moveit.motion_should_fail = False

        # 7. Emergency stop abort mid-motion
        states.clear()
        pick_place._core.reset()
        moveit.motion_delay_sec = 0.5
        res_holder = {'res': None}
        t_estop = threading.Thread(
            target=lambda: res_holder.__setitem__('res', pick_place.run_pick_place_cycle()),
            daemon=True,
        )
        t_estop.start()
        time.sleep(0.15)
        estop_pub.publish(Bool(data=True))
        t_estop.join(timeout=5.0)
        assert res_holder['res'] is False
        _wait_state(states, 'ABORTED')
        assert 'ABORTED' in states
        pick_place._emergency_stop = False
        moveit.motion_delay_sec = 0.02

        # 8. Arbitrary Object B & arbitrary Drop B with missed-grasp retry + configured retry limits
        vision._timer.cancel()
        states.clear()
        moveit.recorded_ik_poses.clear()
        pick_place._core.reset()
        pick_place.set_parameters([
            Parameter('place_pose.x', Parameter.Type.DOUBLE, 0.42),
            Parameter('place_pose.y', Parameter.Type.DOUBLE, -0.22),
            Parameter('place_pose.z', Parameter.Type.DOUBLE, 0.19),
            Parameter('max_grasp_retries', Parameter.Type.INTEGER, 2),
        ])

        arr = Detection3DArray()
        arr.header.frame_id = 'camera_color_optical_frame'
        det_b = Detection3D()
        det_b.id = 'obj_arbitrary_b'
        det_b.header.frame_id = 'camera_color_optical_frame'
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = 'workpiece'
        hyp.hypothesis.score = 0.97
        # camera at (0.50, 0.00, 1.10) with Rx(pi) -> base (0.60, 0.22, 0.18)
        hyp.pose.pose.position.x = 0.10
        hyp.pose.pose.position.y = -0.22
        hyp.pose.pose.position.z = 0.92
        hyp.pose.pose.orientation.w = 1.0
        det_b.results.append(hyp)
        arr.detections.append(det_b)

        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, False)])

        def restore_after_two_retries():
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline:
                if states.count('RETRY_GRASP') >= 2:
                    gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, True)])
                    return
                time.sleep(0.02)

        det_pub.publish(arr)
        time.sleep(0.1)
        t_r2 = threading.Thread(target=restore_after_two_retries, daemon=True)
        t_r2.start()
        assert pick_place.run_pick_place_cycle() is True
        t_r2.join(timeout=3.0)
        _wait_state(states, 'COMPLETED')
        assert states.count('RETRY_GRASP') == 2
        assert (0.6, 0.22, 0.32) in moveit.recorded_ik_poses
        assert (0.42, -0.22, 0.33) in moveit.recorded_ik_poses

        # Retry limit = 0: immediate safe abort without RETRY_GRASP or LIFT_OBJECT
        states.clear()
        pick_place._core.reset()
        pick_place.set_parameters([Parameter('max_grasp_retries', Parameter.Type.INTEGER, 0)])
        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, False)])
        det_pub.publish(arr)
        time.sleep(0.1)
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ABORTED')
        assert 'RETRY_GRASP' not in states
        assert 'LIFT_OBJECT' not in states
        gripper.set_parameters([Parameter('sim_part_present', Parameter.Type.BOOL, True)])

        # 9. Broker unavailable / disconnected safety stop
        states.clear()
        pick_place._core.reset()
        gripper._core.set_mqtt_connected(False)
        time.sleep(0.15)
        assert pick_place.run_pick_place_cycle() is False
        _wait_state(states, 'ERROR')
        assert 'ERROR' in states

    _run_stack_test(scenario)
