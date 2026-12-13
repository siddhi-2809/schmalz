"""ROS 2 simulated vision publisher node with TF2 camera-to-base transformation."""

import json
from typing import List, Optional

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, TransformStamped
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, String
import tf2_geometry_msgs  # noqa: F401 - registers PoseStamped with tf2_ros.Buffer
import tf2_ros
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from ur5e_pick_place.vision.vision_core import (
    EvaluatedDetection,
    LOW_CONFIDENCE_STATUS,
    PoseData,
    SimulatedDetection,
    VALID_SCENARIOS,
    VALID_STATUS,
    WorkspaceBounds,
    evaluate_detection,
    get_scenario_detections,
    select_best_candidate,
)


def _pose_data_to_msg(pose: PoseData) -> Pose:
    msg = Pose()
    msg.position.x = float(pose.x)
    msg.position.y = float(pose.y)
    msg.position.z = float(pose.z)
    msg.orientation.x = float(pose.qx)
    msg.orientation.y = float(pose.qy)
    msg.orientation.z = float(pose.qz)
    msg.orientation.w = float(pose.qw)
    return msg


def _msg_to_pose_data(msg: Pose) -> PoseData:
    return PoseData(
        x=float(msg.position.x),
        y=float(msg.position.y),
        z=float(msg.position.z),
        qx=float(msg.orientation.x),
        qy=float(msg.orientation.y),
        qz=float(msg.orientation.z),
        qw=float(msg.orientation.w),
    )


class VisionPublisherNode(Node):
    """Publishes simulated object detections and TF2-transformed candidate poses."""

    def __init__(self) -> None:
        super().__init__('vision_publisher_node')
        self._declare_parameters()
        self._load_parameters()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)

        if self._publish_static_camera_tf:
            self._broadcast_camera_tf()

        self.detections_pub = self.create_publisher(
            Detection3DArray, '/vision/detections', 10
        )
        self.candidate_pose_pub = self.create_publisher(
            PoseStamped, '/vision/candidate_pose', 10
        )
        self.candidate_poses_pub = self.create_publisher(
            PoseArray, '/vision/candidate_poses', 10
        )
        self.status_pub = self.create_publisher(
            String, '/vision/detection_status', 10
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, '/vision/markers', 10
        )

        self.add_on_set_parameters_callback(self._on_parameters_changed)
        self._timer = self.create_timer(1.0 / self._publish_rate_hz, self._publish_cycle)

        self.get_logger().info(
            f'vision_publisher_node started (scenario={self._scenario}, '
            f'confidence_threshold={self._confidence_threshold:.2f}, '
            f'camera_frame={self._camera_frame_id}, base_frame={self._base_frame_id})'
        )

    def _declare_parameters(self) -> None:
        self.declare_parameter('publish_rate_hz', 2.0)
        self.declare_parameter('scenario', 'all')
        self.declare_parameter('confidence_threshold', 0.70)
        self.declare_parameter('camera_frame_id', 'camera_color_optical_frame')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('publish_static_camera_tf', True)

        self.declare_parameter('camera_tf.x', 0.50)
        self.declare_parameter('camera_tf.y', 0.00)
        self.declare_parameter('camera_tf.z', 1.10)
        self.declare_parameter('camera_tf.qx', 1.0)
        self.declare_parameter('camera_tf.qy', 0.0)
        self.declare_parameter('camera_tf.qz', 0.0)
        self.declare_parameter('camera_tf.qw', 0.0)

        self.declare_parameter('workspace_bounds.x_min', 0.15)
        self.declare_parameter('workspace_bounds.x_max', 0.80)
        self.declare_parameter('workspace_bounds.y_min', -0.55)
        self.declare_parameter('workspace_bounds.y_max', 0.55)
        self.declare_parameter('workspace_bounds.z_min', 0.02)
        self.declare_parameter('workspace_bounds.z_max', 0.60)
        self.declare_parameter('workspace_bounds.r_min', 0.18)
        self.declare_parameter('workspace_bounds.r_max', 0.82)

    def _load_parameters(self) -> None:
        self._publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        if self._publish_rate_hz <= 0.0:
            raise ValueError('publish_rate_hz must be > 0')

        self._scenario = str(self.get_parameter('scenario').value)
        if self._scenario not in VALID_SCENARIOS:
            raise ValueError(f'scenario must be one of {VALID_SCENARIOS}')

        self._confidence_threshold = float(self.get_parameter('confidence_threshold').value)
        if not 0.0 <= self._confidence_threshold <= 1.0:
            raise ValueError('confidence_threshold must be in [0.0, 1.0]')

        self._camera_frame_id = str(self.get_parameter('camera_frame_id').value)
        self._base_frame_id = str(self.get_parameter('base_frame_id').value)
        self._publish_static_camera_tf = bool(
            self.get_parameter('publish_static_camera_tf').value
        )
        self._workspace_bounds = WorkspaceBounds(
            x_min=float(self.get_parameter('workspace_bounds.x_min').value),
            x_max=float(self.get_parameter('workspace_bounds.x_max').value),
            y_min=float(self.get_parameter('workspace_bounds.y_min').value),
            y_max=float(self.get_parameter('workspace_bounds.y_max').value),
            z_min=float(self.get_parameter('workspace_bounds.z_min').value),
            z_max=float(self.get_parameter('workspace_bounds.z_max').value),
            r_min=float(self.get_parameter('workspace_bounds.r_min').value),
            r_max=float(self.get_parameter('workspace_bounds.r_max').value),
        )

    def _on_parameters_changed(self, params) -> SetParametersResult:
        new_scenario = self._scenario
        new_threshold = self._confidence_threshold
        new_rate = self._publish_rate_hz
        bounds_dict = {
            'x_min': self._workspace_bounds.x_min,
            'x_max': self._workspace_bounds.x_max,
            'y_min': self._workspace_bounds.y_min,
            'y_max': self._workspace_bounds.y_max,
            'z_min': self._workspace_bounds.z_min,
            'z_max': self._workspace_bounds.z_max,
            'r_min': self._workspace_bounds.r_min,
            'r_max': self._workspace_bounds.r_max,
        }
        immutable = {
            'camera_frame_id',
            'base_frame_id',
            'publish_static_camera_tf',
            'camera_tf.x',
            'camera_tf.y',
            'camera_tf.z',
            'camera_tf.qx',
            'camera_tf.qy',
            'camera_tf.qz',
            'camera_tf.qw',
        }

        for param in params:
            if param.name in immutable:
                return SetParametersResult(
                    successful=False,
                    reason=f'Parameter {param.name} is read-only after startup',
                )
            if param.name == 'scenario':
                if param.value not in VALID_SCENARIOS:
                    return SetParametersResult(
                        successful=False,
                        reason=f'Invalid scenario {param.value}; expected {VALID_SCENARIOS}',
                    )
                new_scenario = str(param.value)
            elif param.name == 'confidence_threshold':
                val = float(param.value)
                if not 0.0 <= val <= 1.0:
                    return SetParametersResult(
                        successful=False,
                        reason='confidence_threshold must be between 0.0 and 1.0',
                    )
                new_threshold = val
            elif param.name == 'publish_rate_hz':
                val = float(param.value)
                if val <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate_hz must be > 0.0',
                    )
                new_rate = val
            elif param.name.startswith('workspace_bounds.'):
                field = param.name.split('.', 1)[1]
                if field in bounds_dict:
                    bounds_dict[field] = float(param.value)

        new_bounds = WorkspaceBounds(**bounds_dict)
        if (
            new_bounds.x_min > new_bounds.x_max
            or new_bounds.y_min > new_bounds.y_max
            or new_bounds.z_min > new_bounds.z_max
            or new_bounds.r_min > new_bounds.r_max
        ):
            return SetParametersResult(
                successful=False,
                reason='workspace_bounds min values must be <= max values',
            )

        self._scenario = new_scenario
        self._confidence_threshold = new_threshold
        self._workspace_bounds = new_bounds
        if new_rate != self._publish_rate_hz:
            self._publish_rate_hz = new_rate
            self._timer.cancel()
            self._timer = self.create_timer(1.0 / self._publish_rate_hz, self._publish_cycle)

        return SetParametersResult(successful=True)

    def _broadcast_camera_tf(self) -> None:
        tf_msg = TransformStamped()
        tf_msg.header.stamp = self.get_clock().now().to_msg()
        tf_msg.header.frame_id = self._base_frame_id
        tf_msg.child_frame_id = self._camera_frame_id
        tf_msg.transform.translation.x = float(self.get_parameter('camera_tf.x').value)
        tf_msg.transform.translation.y = float(self.get_parameter('camera_tf.y').value)
        tf_msg.transform.translation.z = float(self.get_parameter('camera_tf.z').value)
        tf_msg.transform.rotation.x = float(self.get_parameter('camera_tf.qx').value)
        tf_msg.transform.rotation.y = float(self.get_parameter('camera_tf.qy').value)
        tf_msg.transform.rotation.z = float(self.get_parameter('camera_tf.qz').value)
        tf_msg.transform.rotation.w = float(self.get_parameter('camera_tf.qw').value)
        self.static_broadcaster.sendTransform(tf_msg)

    def _transform_to_base(self, detection: SimulatedDetection) -> Optional[PoseData]:
        target_time = Time()
        if not self.tf_buffer.can_transform(
            self._base_frame_id, detection.camera_frame_id, target_time
        ):
            self.get_logger().warning(
                f'TF2 transform not yet available: '
                f'{detection.camera_frame_id} -> {self._base_frame_id}'
            )
            return None

        pose_cam = PoseStamped()
        # Static/latest TF lookup avoids extrapolation delays on simulated timestamps.
        pose_cam.header.stamp = target_time.to_msg()
        pose_cam.header.frame_id = detection.camera_frame_id
        pose_cam.pose = _pose_data_to_msg(detection.camera_pose)

        try:
            pose_base = self.tf_buffer.transform(pose_cam, self._base_frame_id)
            return _msg_to_pose_data(pose_base.pose)
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as exc:
            self.get_logger().warning(
                f'TF2 transform failed for {detection.object_id} '
                f'({detection.camera_frame_id} -> {self._base_frame_id}): {exc}'
            )
            return None

    def _publish_cycle(self) -> None:
        stamp = self.get_clock().now().to_msg()
        detections = get_scenario_detections(self._scenario, self._camera_frame_id)

        det_array = Detection3DArray()
        det_array.header.stamp = stamp
        det_array.header.frame_id = self._camera_frame_id

        evaluated: List[EvaluatedDetection] = []
        for det in detections:
            det_msg = Detection3D()
            det_msg.header.stamp = stamp
            det_msg.header.frame_id = det.camera_frame_id
            det_msg.id = det.object_id

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = det.object_class
            hyp.hypothesis.score = float(det.confidence)
            hyp.pose.pose = _pose_data_to_msg(det.camera_pose)
            det_msg.results.append(hyp)

            det_msg.bbox.center = _pose_data_to_msg(det.camera_pose)
            det_msg.bbox.size.x = 0.05
            det_msg.bbox.size.y = 0.05
            det_msg.bbox.size.z = 0.05
            det_array.detections.append(det_msg)

            base_pose = self._transform_to_base(det)
            evaluated.append(
                evaluate_detection(
                    detection=det,
                    base_pose=base_pose,
                    base_frame_id=self._base_frame_id,
                    confidence_threshold=self._confidence_threshold,
                    bounds=self._workspace_bounds,
                )
            )

        self.detections_pub.publish(det_array)
        self._publish_candidate_poses(stamp, evaluated)
        self._publish_status(evaluated)
        self._publish_markers(stamp, evaluated)

    def _publish_candidate_poses(
        self, stamp, evaluated: List[EvaluatedDetection]
    ) -> None:
        pose_array = PoseArray()
        pose_array.header.stamp = stamp
        pose_array.header.frame_id = self._base_frame_id

        for item in evaluated:
            if item.valid and item.base_pose is not None:
                pose_array.poses.append(_pose_data_to_msg(item.base_pose))

        self.candidate_poses_pub.publish(pose_array)

        best = select_best_candidate(evaluated)
        if best is not None and best.base_pose is not None:
            best_msg = PoseStamped()
            best_msg.header.stamp = stamp
            best_msg.header.frame_id = self._base_frame_id
            best_msg.pose = _pose_data_to_msg(best.base_pose)
            self.candidate_pose_pub.publish(best_msg)

    def _publish_status(self, evaluated: List[EvaluatedDetection]) -> None:
        payload = {
            'scenario': self._scenario,
            'confidence_threshold': self._confidence_threshold,
            'detections': [item.to_status_dict() for item in evaluated],
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.status_pub.publish(msg)

    def _publish_markers(self, stamp, evaluated: List[EvaluatedDetection]) -> None:
        markers = MarkerArray()
        clear_marker = Marker()
        clear_marker.header.stamp = stamp
        clear_marker.header.frame_id = self._base_frame_id
        clear_marker.action = Marker.DELETEALL
        markers.markers.append(clear_marker)

        for idx, item in enumerate(evaluated):
            if item.base_pose is None:
                continue
            marker = Marker()
            marker.header.stamp = stamp
            marker.header.frame_id = self._base_frame_id
            marker.ns = 'vision_detections'
            marker.id = idx + 1
            marker.type = Marker.CUBE
            marker.action = Marker.ADD
            marker.pose = _pose_data_to_msg(item.base_pose)
            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05
            marker.color = _status_color(item.validity_status)
            markers.markers.append(marker)

        self.markers_pub.publish(markers)


def _status_color(status: str) -> ColorRGBA:
    if status == VALID_STATUS:
        return ColorRGBA(r=0.1, g=0.85, b=0.2, a=0.9)
    if status == LOW_CONFIDENCE_STATUS:
        return ColorRGBA(r=0.95, g=0.8, b=0.1, a=0.85)
    return ColorRGBA(r=0.9, g=0.15, b=0.15, a=0.85)


def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[VisionPublisherNode] = None
    try:
        node = VisionPublisherNode()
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
