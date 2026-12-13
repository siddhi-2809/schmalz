"""ROS 2 UR5e pick-and-place controller node integrating Vision, TF2, MoveIt 2, and Gripper."""

import json
import math
import threading
import time
import uuid
from typing import Dict, List, Optional

from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    PlanningOptions,
    PlanningScene,
    RobotState,
)
from moveit_msgs.srv import ApplyPlanningScene, GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped with tf2_ros.Buffer
import tf2_ros
from vision_msgs.msg import Detection3DArray

from ur5e_pick_place.pick_place.pick_place_core import (
    GripperFeedback,
    PickPlaceConfig,
    PickPlaceControllerCore,
    PickPlaceState,
    TransitionRecord,
    compute_tool0_pose,
)
from ur5e_pick_place.vision.vision_core import PoseData, SimulatedDetection, WorkspaceBounds


UR5E_JOINTS = (
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint',
)

HOME_JOINT_POSITIONS = (0.0, -1.5707, 1.5707, -1.5707, -1.5707, 0.0)


class PickPlaceNode(Node):
    """Executes the 15-step pick-and-place state machine using MoveIt 2 and gripper MQTT/ROS."""

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__('pick_place_node', parameter_overrides=parameter_overrides)
        self._lock = threading.RLock()
        self._declare_parameters()
        self._config = self._load_config()

        self._planning_group = str(self.get_parameter('planning_group').value)
        self._base_frame = str(self.get_parameter('base_frame_id').value)
        self._ee_link = str(self.get_parameter('ee_link').value)
        self._auto_start = bool(self.get_parameter('auto_start').value)

        self._core = PickPlaceControllerCore(
            self._config,
            on_transition=self._on_transition,
        )

        # TF2 for camera-to-base transformation
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Latest cached inputs
        self._latest_detections: Optional[Detection3DArray] = None
        self._latest_detection_status: Dict[str, dict] = {}
        self._latest_gripper: Optional[GripperFeedback] = None
        self._latest_gripper_ts: float = 0.0
        self._latest_joint_state: Optional[JointState] = None
        self._emergency_stop = False
        self._shutdown_event = threading.Event()
        self._cycle_running = False
        self._cycle_completed_once = False
        self._active_goal_handle = None

        # ROS 2 Pubs / Subs
        self.state_pub = self.create_publisher(String, '/pick_place/state', 10)
        self.gripper_cmd_pub = self.create_publisher(String, '/gripper/command', 10)

        self.create_subscription(
            Detection3DArray, '/vision/detections', self._on_detections, 10
        )
        self.create_subscription(
            String, '/vision/detection_status', self._on_detection_status, 10
        )
        self.create_subscription(
            String, '/gripper/state', self._on_gripper_state, 10
        )
        self.create_subscription(
            JointState, '/joint_states', self._on_joint_states, 10
        )
        self.create_subscription(
            Bool, '/pick_place/emergency_stop', self._on_emergency_stop, 10
        )
        self.create_subscription(
            String, '/pick_place/trigger', self._on_trigger, 10
        )

        # MoveIt 2 Action & Services
        self.move_group_client = ActionClient(self, MoveGroup, '/move_action')
        self.jtc_probe_client = ActionClient(
            self,
            FollowJointTrajectory,
            '/joint_trajectory_controller/follow_joint_trajectory',
        )
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.scene_client = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

        self._worker_thread: Optional[threading.Thread] = None
        if self._auto_start:
            self._start_cycle_thread()

        self.get_logger().info(
            f'pick_place_node initialized (group={self._planning_group}, '
            f'base_frame={self._base_frame}, ee_link={self._ee_link}, '
            f'auto_start={self._auto_start})'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('planning_group', 'ur_manipulator')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('ee_link', 'tool0')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('confidence_threshold', 0.70)
        self.declare_parameter('approach_distance_m', 0.12)
        self.declare_parameter('retreat_distance_m', 0.12)
        self.declare_parameter('lift_distance_m', 0.15)
        self.declare_parameter('tcp_offset_z_m', 0.14)
        self.declare_parameter('max_grasp_retries', 1)
        self.declare_parameter('motion_timeout_sec', 60.0)
        self.declare_parameter('gripper_timeout_sec', 5.0)
        self.declare_parameter('settling_delay_sec', 0.3)
        self.declare_parameter('velocity_scaling', 0.18)
        self.declare_parameter('acceleration_scaling', 0.15)
        self.declare_parameter('publish_workbench_collision', True)
        self.declare_parameter('wait_for_controller', True)

        self.declare_parameter('place_pose.x', 0.35)
        self.declare_parameter('place_pose.y', -0.35)
        self.declare_parameter('place_pose.z', 0.16)

        self.declare_parameter('workspace_bounds.x_min', 0.15)
        self.declare_parameter('workspace_bounds.x_max', 0.80)
        self.declare_parameter('workspace_bounds.y_min', -0.55)
        self.declare_parameter('workspace_bounds.y_max', 0.55)
        self.declare_parameter('workspace_bounds.z_min', 0.02)
        self.declare_parameter('workspace_bounds.z_max', 0.60)
        self.declare_parameter('workspace_bounds.r_min', 0.18)
        self.declare_parameter('workspace_bounds.r_max', 0.82)

    def _load_config(self) -> PickPlaceConfig:
        return PickPlaceConfig(
            confidence_threshold=float(self.get_parameter('confidence_threshold').value),
            approach_distance_m=float(self.get_parameter('approach_distance_m').value),
            retreat_distance_m=float(self.get_parameter('retreat_distance_m').value),
            lift_distance_m=float(self.get_parameter('lift_distance_m').value),
            tcp_offset_z_m=float(self.get_parameter('tcp_offset_z_m').value),
            place_pose=PoseData(
                x=float(self.get_parameter('place_pose.x').value),
                y=float(self.get_parameter('place_pose.y').value),
                z=float(self.get_parameter('place_pose.z').value),
                qx=1.0,
                qy=0.0,
                qz=0.0,
                qw=0.0,
            ),
            max_grasp_retries=int(self.get_parameter('max_grasp_retries').value),
            motion_timeout_sec=float(self.get_parameter('motion_timeout_sec').value),
            gripper_timeout_sec=float(self.get_parameter('gripper_timeout_sec').value),
            settling_delay_sec=float(self.get_parameter('settling_delay_sec').value),
            workspace_bounds=WorkspaceBounds(
                x_min=float(self.get_parameter('workspace_bounds.x_min').value),
                x_max=float(self.get_parameter('workspace_bounds.x_max').value),
                y_min=float(self.get_parameter('workspace_bounds.y_min').value),
                y_max=float(self.get_parameter('workspace_bounds.y_max').value),
                z_min=float(self.get_parameter('workspace_bounds.z_min').value),
                z_max=float(self.get_parameter('workspace_bounds.z_max').value),
                r_min=float(self.get_parameter('workspace_bounds.r_min').value),
                r_max=float(self.get_parameter('workspace_bounds.r_max').value),
            ),
        )

    def _on_transition(self, rec: TransitionRecord) -> None:
        payload = {
            'previous_state': rec.previous_state.value,
            'state': rec.new_state.value,
            'reason': rec.reason,
            'object_id': rec.object_id,
            'grasp_attempt': rec.grasp_attempt,
            'timestamp': round(time.monotonic(), 4),
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.state_pub.publish(msg)
        self.get_logger().info(
            f'[STATE] {rec.previous_state.value} -> {rec.new_state.value} | '
            f'obj={rec.object_id} attempt={rec.grasp_attempt} | {rec.reason}'
        )

    def _on_detections(self, msg: Detection3DArray) -> None:
        with self._lock:
            self._latest_detections = msg

    def _on_detection_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            by_id = {d['object_id']: d for d in data.get('detections', []) if 'object_id' in d}
            with self._lock:
                self._latest_detection_status = by_id
        except Exception as exc:
            self.get_logger().warning(f'Malformed /vision/detection_status: {exc}')

    def _on_gripper_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            fb = GripperFeedback(
                state=str(data.get('state', 'DISCONNECTED')),
                gripper_closed=int(data.get('gripper_closed', 0)),
                part_gripped=int(data.get('part_gripped', 0)),
                mqtt_connected=bool(data.get('mqtt_connected', False)),
                iodd_loaded=bool(data.get('iodd_loaded', False)),
                last_error=str(data.get('last_error', '')),
            )
            with self._lock:
                self._latest_gripper = fb
                self._latest_gripper_ts = time.monotonic()
        except Exception as exc:
            self.get_logger().warning(f'Malformed /gripper/state JSON: {exc}')

    def _on_joint_states(self, msg: JointState) -> None:
        with self._lock:
            self._latest_joint_state = msg

    def _on_emergency_stop(self, msg: Bool) -> None:
        if msg.data:
            self._emergency_stop = True
            self.get_logger().error('Emergency stop triggered!')
            self._cancel_active_motion()

    def _on_trigger(self, msg: String) -> None:
        cmd = msg.data.strip().upper()
        if cmd in ('START', 'RUN'):
            self._start_cycle_thread()
        elif cmd == 'ABORT':
            self._emergency_stop = True
            self._cancel_active_motion()

    def _start_cycle_thread(self) -> None:
        with self._lock:
            if self._cycle_running:
                return
            self._cycle_running = True
            self._emergency_stop = False
        self._worker_thread = threading.Thread(target=self.run_pick_place_cycle, daemon=True)
        self._worker_thread.start()

    def _cancel_active_motion(self) -> None:
        handle = self._active_goal_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass

    def _check_safety(self) -> bool:
        if self._shutdown_event.is_set():
            self._core.abort('Shutdown requested')
            return False
        if self._emergency_stop:
            self._core.abort('Emergency stop asserted')
            return False
        with self._lock:
            fb = self._latest_gripper
            ts = self._latest_gripper_ts
        if fb is not None and (time.monotonic() - ts) > self._config.gripper_timeout_sec:
            self._core.abort('Gripper telemetry timed out', error=True)
            return False
        ok, reason = self._core.check_broker_safety(fb)
        if not ok:
            self._core.abort(reason, error=True)
            return False
        return True

    def _wait_for_prerequisites(self, timeout_sec: float = 45.0) -> bool:
        wait_ctrl = bool(self.get_parameter('wait_for_controller').value)
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline and not self._shutdown_event.is_set():
            if self._emergency_stop:
                return False
            with self._lock:
                has_joints = self._latest_joint_state is not None
                fb = self._latest_gripper
            move_ready = self.move_group_client.wait_for_server(timeout_sec=0.2)
            ik_ready = self.ik_client.wait_for_service(timeout_sec=0.2)
            ctrl_ready = (
                self.jtc_probe_client.wait_for_server(timeout_sec=0.2)
                if wait_ctrl
                else True
            )
            if (
                has_joints
                and fb is not None
                and fb.mqtt_connected
                and move_ready
                and ik_ready
                and ctrl_ready
            ):
                if wait_ctrl:
                    # Allow MoveIt's internal SimpleControllerManager to finish connecting.
                    time.sleep(1.5)
                return True
            time.sleep(0.2)
        return False

    def _publish_workbench_scene(self) -> None:
        if not bool(self.get_parameter('publish_workbench_collision').value):
            return
        if not self.scene_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warning('/apply_planning_scene service unavailable')
            return
        table = CollisionObject()
        table.header.frame_id = self._base_frame
        table.id = 'workbench_table'
        table.operation = CollisionObject.ADD

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.60, 1.10, 0.12]
        pose = PoseStamped().pose
        pose.position.x = 0.55
        pose.position.y = 0.00
        pose.position.z = 0.06
        pose.orientation.w = 1.0
        table.primitives.append(box)
        table.primitive_poses.append(pose)

        scene = PlanningScene()
        scene.is_diff = True
        scene.world.collision_objects.append(table)

        req = ApplyPlanningScene.Request(scene=scene)
        fut = self.scene_client.call_async(req)
        self._wait_future(fut, timeout_sec=3.0)

    def _wait_future(self, future, timeout_sec: float):
        deadline = time.monotonic() + timeout_sec
        while not future.done() and time.monotonic() < deadline:
            if self._shutdown_event.is_set() or self._emergency_stop:
                return None
            time.sleep(0.05)
        if not future.done():
            return None
        return future.result()

    def _call_ik_once(
        self,
        pose_base: PoseData,
        seed_positions: Optional[List[float]],
    ) -> Optional[List[float]]:
        req = GetPositionIK.Request()
        req.ik_request.group_name = self._planning_group
        req.ik_request.ik_link_name = self._ee_link
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = 2

        if seed_positions is not None:
            seed_js = JointState()
            seed_js.name = list(UR5E_JOINTS)
            seed_js.position = [float(v) for v in seed_positions]
            req.ik_request.robot_state = RobotState(joint_state=seed_js)
        else:
            with self._lock:
                js = self._latest_joint_state
            if js is not None:
                req.ik_request.robot_state = RobotState(joint_state=js)

        ps = PoseStamped()
        ps.header.frame_id = self._base_frame
        ps.pose.position.x = pose_base.x
        ps.pose.position.y = pose_base.y
        ps.pose.position.z = pose_base.z
        ps.pose.orientation.x = pose_base.qx
        ps.pose.orientation.y = pose_base.qy
        ps.pose.orientation.z = pose_base.qz
        ps.pose.orientation.w = pose_base.qw
        req.ik_request.pose_stamped = ps

        resp = self._wait_future(self.ik_client.call_async(req), timeout_sec=4.0)
        if resp is None or resp.error_code.val != 1:
            return None

        name_to_pos = dict(
            zip(resp.solution.joint_state.name, resp.solution.joint_state.position)
        )
        return [float(name_to_pos[j]) for j in UR5E_JOINTS]

    def _compute_ik(
        self,
        pose_base: PoseData,
        seed_positions: Optional[List[float]] = None,
    ) -> Optional[List[float]]:
        if not self.ik_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().error('/compute_ik service unavailable')
            return None

        sol = self._call_ik_once(pose_base, seed_positions)
        if sol is None:
            self.get_logger().warning(f'MoveIt IK failed for {pose_base}')
            return None

        if seed_positions is not None:
            l1_dist = sum(abs(a - b) for a, b in zip(sol, seed_positions))
            if l1_dist > 4.0:
                pan_hint = math.atan2(pose_base.y, pose_base.x)
                fwd_seed = [pan_hint, -1.5707, 1.70, -1.70, -1.5707, pan_hint]
                alt = self._call_ik_once(pose_base, fwd_seed)
                if alt is not None:
                    alt_dist = sum(abs(a - b) for a, b in zip(alt, seed_positions))
                    if alt_dist < l1_dist:
                        return alt
        return sol

    def _move_to_joints(self, joint_targets: List[float], label: str) -> bool:
        if not self._check_safety():
            return False
        if not self.move_group_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error('/move_action server unavailable')
            return False

        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = self._planning_group
        req.num_planning_attempts = 10
        req.allowed_planning_time = 10.0
        req.max_velocity_scaling_factor = float(
            self.get_parameter('velocity_scaling').value
        )
        req.max_acceleration_scaling_factor = float(
            self.get_parameter('acceleration_scaling').value
        )

        constraints = Constraints()
        for name, target in zip(UR5E_JOINTS, joint_targets):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(target)
            jc.tolerance_above = 0.01
            jc.tolerance_below = 0.01
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        req.goal_constraints.append(constraints)

        goal.request = req
        goal.planning_options = PlanningOptions(plan_only=False, replan=True, replan_attempts=2)

        send_fut = self.move_group_client.send_goal_async(goal)
        goal_handle = self._wait_future(send_fut, timeout_sec=5.0)
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'MoveIt rejected goal for {label}')
            return False

        self._active_goal_handle = goal_handle
        try:
            res = self._wait_future(
                goal_handle.get_result_async(),
                timeout_sec=self._config.motion_timeout_sec,
            )
            if res is None:
                self.get_logger().error(f'MoveIt execution timed out for {label}')
                self._cancel_active_motion()
                return False
            err_val = res.result.error_code.val
            if err_val != 1:
                self.get_logger().error(
                    f'MoveIt planning/execution failed for {label} (error_code={err_val})'
                )
                return False
            return True
        finally:
            self._active_goal_handle = None

    def _send_gripper_command(self, cmd: str) -> str:
        cmd_id = f'pp-{cmd.lower()}-{uuid.uuid4().hex[:8]}'
        msg = String()
        msg.data = json.dumps({'command': cmd, 'command_id': cmd_id})
        self.gripper_cmd_pub.publish(msg)
        return cmd_id

    def _wait_gripper_open(self) -> bool:
        self._send_gripper_command('OPEN')
        deadline = time.monotonic() + self._config.gripper_timeout_sec
        while time.monotonic() < deadline:
            if not self._check_safety():
                return False
            with self._lock:
                fb = self._latest_gripper
            if fb is not None and fb.state == 'IDLE' and fb.gripper_closed == 0:
                return True
            time.sleep(0.05)
        self._core.abort('Timed out waiting for gripper OPEN', error=True)
        return False

    def _transform_camera_pose(self, det: SimulatedDetection) -> Optional[PoseData]:
        target_time = Time()
        if not self.tf_buffer.can_transform(self._base_frame, det.camera_frame_id, target_time):
            self.get_logger().warning(
                f'TF2 transform unavailable: {det.camera_frame_id} -> {self._base_frame}'
            )
            return None
        ps = PoseStamped()
        ps.header.stamp = target_time.to_msg()
        ps.header.frame_id = det.camera_frame_id
        ps.pose.position.x = det.camera_pose.x
        ps.pose.position.y = det.camera_pose.y
        ps.pose.position.z = det.camera_pose.z
        ps.pose.orientation.x = det.camera_pose.qx
        ps.pose.orientation.y = det.camera_pose.qy
        ps.pose.orientation.z = det.camera_pose.qz
        ps.pose.orientation.w = det.camera_pose.qw
        try:
            out = self.tf_buffer.transform(ps, self._base_frame)
            p = out.pose
            return PoseData(
                x=float(p.position.x),
                y=float(p.position.y),
                z=float(p.position.z),
                qx=float(p.orientation.x),
                qy=float(p.orientation.y),
                qz=float(p.orientation.z),
                qw=float(p.orientation.w),
            )
        except Exception as exc:
            self.get_logger().error(f'TF2 transform failed: {exc}')
            return None

    def _select_detection_from_topics(self) -> Optional[SimulatedDetection]:
        with self._lock:
            msg = self._latest_detections
            status_map = dict(self._latest_detection_status)
        if msg is None or not msg.detections:
            return None

        # Prefer highest-confidence detection so valid candidates are tried first,
        # while still validating and filtering invalid/low-conf detections explicitly.
        candidates: List[SimulatedDetection] = []
        for d in msg.detections:
            if not d.results:
                continue
            hyp = d.results[0]
            p = hyp.pose.pose
            st = status_map.get(d.id, {})
            raw_valid = st.get('validity_status') != 'INVALID_DETECTION'
            candidates.append(
                SimulatedDetection(
                    object_id=d.id,
                    object_class=hyp.hypothesis.class_id,
                    camera_pose=PoseData(
                        x=float(p.position.x),
                        y=float(p.position.y),
                        z=float(p.position.z),
                        qx=float(p.orientation.x),
                        qy=float(p.orientation.y),
                        qz=float(p.orientation.z),
                        qw=float(p.orientation.w),
                    ),
                    confidence=float(hyp.hypothesis.score),
                    raw_valid=raw_valid,
                    camera_frame_id=d.header.frame_id or msg.header.frame_id,
                )
            )
        if not candidates:
            return None
        candidates.sort(key=lambda item: item.confidence, reverse=True)
        for cand in candidates:
            ok, reason = self._core.validate_camera_detection(cand)
            if not ok:
                self.get_logger().info(f'Skipping detection {cand.object_id}: {reason}')
                continue
            base_pose = self._transform_camera_pose(cand)
            ok_tf, reason_tf = self._core.validate_transformed_pose(
                cand, base_pose, self._base_frame
            )
            if not ok_tf:
                self.get_logger().info(f'Skipping detection {cand.object_id}: {reason_tf}')
                continue
            return cand
        return None

    def _handle_motion_failure(self, label: str) -> None:
        if self._core.state in (PickPlaceState.ABORTED, PickPlaceState.ERROR):
            return
        if self._emergency_stop:
            self._core.abort('Emergency stop asserted')
        elif self._shutdown_event.is_set():
            self._core.abort('Shutdown requested')
        else:
            self._core.abort(f'Motion planning failed for {label}', error=True)

    def run_pick_place_cycle(self) -> bool:
        """Execute the full 15-step pick-and-place sequence."""
        try:
            self._config = self._load_config()
            self._core.config = self._config
            if self._core.state != PickPlaceState.HOME or self._core.grasp_attempt != 0:
                self._core.reset()
            if not self._wait_for_prerequisites():
                if self._emergency_stop:
                    self._core.abort('Emergency stop asserted')
                else:
                    self._core.abort(
                        'Timed out waiting for MoveIt 2, joint_states, or Mosquitto gripper',
                        error=True,
                    )
                return False

            self._publish_workbench_scene()

            # 1. HOME
            self._core.transition(PickPlaceState.HOME, 'Moving UR5e to HOME pose and opening gripper')
            if not self._wait_gripper_open():
                return False
            if not self._move_to_joints(list(HOME_JOINT_POSITIONS), 'HOME'):
                self._handle_motion_failure('HOME')
                return False

            # 2-4. DETECTION -> VALIDATE_DETECTION -> TRANSFORM_CAMERA_TO_BASE
            self._core.transition(PickPlaceState.DETECTION, 'Waiting for vision detections')
            deadline = time.monotonic() + 10.0
            chosen: Optional[SimulatedDetection] = None
            while time.monotonic() < deadline:
                if not self._check_safety():
                    return False
                chosen = self._select_detection_from_topics()
                if chosen is not None and self._core.base_object_pose is not None:
                    break
                time.sleep(0.2)

            if chosen is None or self._core.base_object_pose is None:
                self._core.abort('No valid, in-workspace object detection found')
                return False

            obj_pose = self._core.base_object_pose
            pre_grasp_pose = compute_tool0_pose(
                obj_pose, self._config.tcp_offset_z_m, self._config.approach_distance_m
            )
            grasp_pose = compute_tool0_pose(obj_pose, self._config.tcp_offset_z_m, 0.0)
            lift_pose = compute_tool0_pose(
                obj_pose, self._config.tcp_offset_z_m, self._config.lift_distance_m
            )
            place_pose = compute_tool0_pose(
                self._config.place_pose, self._config.tcp_offset_z_m, 0.0
            )
            place_approach_pose = compute_tool0_pose(
                self._config.place_pose, self._config.tcp_offset_z_m, self._config.retreat_distance_m
            )

            # 5. CHECK REACHABILITY (MoveIt 2 IK + collision check authority)
            self._core.transition(
                PickPlaceState.CHECK_REACHABILITY,
                'Checking MoveIt 2 IK reachability for pre-grasp, grasp, lift, and place',
            )
            ik_pre = self._compute_ik(pre_grasp_pose, list(HOME_JOINT_POSITIONS))
            ik_grasp = self._compute_ik(grasp_pose, ik_pre)
            ik_lift = self._compute_ik(lift_pose, ik_grasp)
            ik_place_approach = self._compute_ik(place_approach_pose, ik_lift)
            ik_place = self._compute_ik(place_pose, ik_place_approach)
            if not all([ik_pre, ik_grasp, ik_lift, ik_place_approach, ik_place]):
                self._core.abort('Target pose unreachable in MoveIt 2 IK / collision check')
                return False

            # 6. MOVE TO PRE-GRASP
            self._core.transition(PickPlaceState.MOVE_TO_PRE_GRASP, 'Moving to pre-grasp pose')
            if not self._move_to_joints(ik_pre, 'PRE_GRASP'):
                self._handle_motion_failure('PRE_GRASP')
                return False

            # 7. MOVE TO GRASP
            self._core.transition(PickPlaceState.MOVE_TO_GRASP, 'Descending to grasp pose')
            if not self._move_to_joints(ik_grasp, 'GRASP'):
                self._handle_motion_failure('GRASP')
                return False

            # 8-9. CLOSE GRIPPER + VERIFY GRIP (with RETRY_GRASP on empty grasp)
            grasped = False
            while not grasped:
                self._core.grasp_attempt += 1
                self._core.transition(
                    PickPlaceState.CLOSE_GRIPPER,
                    f'Closing gripper (attempt {self._core.grasp_attempt})',
                )
                self._send_gripper_command('CLOSE')
                time.sleep(self._config.settling_delay_sec)

                self._core.transition(
                    PickPlaceState.VERIFY_GRIP,
                    f'Verifying grip feedback (attempt {self._core.grasp_attempt})',
                )
                deadline = time.monotonic() + self._config.gripper_timeout_sec
                action = 'ABORT'
                reason = 'Gripper feedback timeout'
                while time.monotonic() < deadline:
                    if not self._check_safety():
                        return False
                    with self._lock:
                        fb = self._latest_gripper
                    if fb is not None:
                        action, reason = self._core.evaluate_grip_feedback(fb)
                        if action != 'WAIT':
                            break
                    time.sleep(0.05)

                if action == 'LIFT':
                    grasped = True
                    break
                if action == 'RETRY':
                    self.get_logger().warning(reason)
                    self._core.transition(PickPlaceState.RETRY_GRASP, reason)
                    if not self._wait_gripper_open():
                        return False
                    time.sleep(self._config.settling_delay_sec)
                    continue

                # Failed retry or fault: NEVER lift or move empty gripper to place
                self.get_logger().error(reason)
                self._wait_gripper_open()
                self._core.transition(PickPlaceState.RETREAT, 'Retreating after failed grasp')
                self._move_to_joints(ik_pre, 'RETREAT_AFTER_FAIL')
                self._core.abort(reason)
                return False

            # 10. LIFT OBJECT
            self._core.transition(PickPlaceState.LIFT_OBJECT, 'Lifting grasped object')
            if not self._move_to_joints(ik_lift, 'LIFT'):
                self._handle_motion_failure('LIFT')
                return False

            # 11. MOVE TO PLACE
            self._core.transition(PickPlaceState.MOVE_TO_PLACE, 'Moving to place region')
            if not self._move_to_joints(ik_place_approach, 'PLACE_APPROACH'):
                self._handle_motion_failure('PLACE_APPROACH')
                return False
            if not self._move_to_joints(ik_place, 'PLACE'):
                self._handle_motion_failure('PLACE')
                return False

            # 12. OPEN GRIPPER
            self._core.transition(PickPlaceState.OPEN_GRIPPER, 'Opening gripper to release object')
            if not self._wait_gripper_open():
                return False

            # 13. VERIFY RELEASE
            self._core.transition(PickPlaceState.VERIFY_RELEASE, 'Verifying object release')
            time.sleep(self._config.settling_delay_sec)
            with self._lock:
                fb_rel = self._latest_gripper
            if fb_rel is None or fb_rel.gripper_closed != 0 or fb_rel.part_gripped != 0:
                self._core.abort('Release verification failed', error=True)
                return False

            # 14. RETREAT
            self._core.transition(PickPlaceState.RETREAT, 'Retreating from place location')
            if not self._move_to_joints(ik_place_approach, 'RETREAT'):
                self._handle_motion_failure('RETREAT')
                return False

            # 15. RETURN HOME
            self._core.transition(PickPlaceState.RETURN_HOME, 'Returning UR5e to HOME')
            if not self._move_to_joints(list(HOME_JOINT_POSITIONS), 'RETURN_HOME'):
                self._handle_motion_failure('RETURN_HOME')
                return False

            self._core.transition(PickPlaceState.COMPLETED, 'Pick-and-place cycle completed')
            self._cycle_completed_once = True
            return True
        finally:
            with self._lock:
                self._cycle_running = False

    def destroy_node(self) -> bool:
        self._shutdown_event.set()
        self._cancel_active_motion()
        return super().destroy_node()


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[PickPlaceNode] = None
    executor: Optional[MultiThreadedExecutor] = None
    try:
        node = PickPlaceNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if executor is not None:
            executor.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
