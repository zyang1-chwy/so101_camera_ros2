#!/usr/bin/env python3
"""Request one object pose from the SO-101 Alice camera and publish an overlay."""

import argparse
import math
import sys
from copy import deepcopy

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from pose_estimation_msgs.srv import EstimatePose
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster


DEFAULT_RGB_TOPIC = "/alice/alice_camera/color/image_raw"
DEFAULT_DEPTH_TOPIC = "/alice/alice_camera/aligned_depth_to_color/image_raw"
DEFAULT_INFO_TOPIC = "/alice/alice_camera/color/camera_info"
DEFAULT_SERVICE = "/detect_object_pose"


def parse_vector(value, length, name):
    parts = [float(x) for x in value.split(",")]
    if len(parts) != length:
        raise argparse.ArgumentTypeError(
            f"{name} expects {length} comma-separated values"
        )
    return tuple(parts)


def parse_args(argv):
    parser = argparse.ArgumentParser(
        description=(
            "Call pose_estimation_msgs/srv/EstimatePose for one object using the "
            "SO-101 Alice camera and publish a projected 3D pose cube image."
        )
    )
    parser.add_argument("object_name", nargs="?", default="cyan_cube")
    parser.add_argument("--service", default=DEFAULT_SERVICE)
    parser.add_argument("--rgb-topic", default=DEFAULT_RGB_TOPIC)
    parser.add_argument("--depth-topic", default=DEFAULT_DEPTH_TOPIC)
    parser.add_argument("--info-topic", default=DEFAULT_INFO_TOPIC)
    parser.add_argument(
        "--overlay-topic",
        default=None,
        help="Defaults to /pose_estimation/<object_name>/overlay_image",
    )
    parser.add_argument(
        "--pose-topic",
        default=None,
        help="Defaults to /pose_estimation/<object_name>/pose",
    )
    parser.add_argument(
        "--camera-info-topic",
        default=None,
        help="Defaults to /pose_estimation/<object_name>/camera_info",
    )
    parser.add_argument(
        "--cube-size",
        type=lambda v: parse_vector(v, 3, "--cube-size"),
        default=(0.05, 0.05, 0.05),
        help="Cube dimensions in meters as x,y,z. Default: 0.05,0.05,0.05",
    )
    parser.add_argument(
        "--cube-offset",
        type=lambda v: parse_vector(v, 3, "--cube-offset"),
        default=(0.0, 0.0, 0.0),
        help=(
            "Offset from the returned object frame to the cube center in meters, "
            "expressed in object-frame axes. Default: 0,0,0"
        ),
    )
    parser.add_argument(
        "--request-period",
        type=float,
        default=1.0,
        help="Seconds between pose requests. Default: 1.0",
    )
    parser.add_argument(
        "--publish-period",
        type=float,
        default=0.2,
        help="Seconds between overlay republishes after a pose is available. Default: 0.2",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="Send one pose request, then keep publishing that overlay.",
    )
    parser.add_argument(
        "--no-tf",
        action="store_true",
        help="Do not broadcast the returned pose as a TF frame.",
    )
    parser.add_argument(
        "--tf-child-frame",
        default=None,
        help="Defaults to the object name.",
    )
    parser.add_argument(
        "--service-timeout",
        type=float,
        default=2.0,
        help="Seconds to wait for the pose estimation service per request. Default: 2.0",
    )
    args, ros_args = parser.parse_known_args(argv)
    return args, ros_args


def quaternion_to_matrix_xyzw(quat):
    x, y, z, w = quat
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)

    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z

    return np.array(
        [
            [1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)],
            [2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)],
            [2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)],
        ],
        dtype=np.float64,
    )


def pose_to_matrix(pose_msg):
    pos = pose_msg.position
    ori = pose_msg.orientation
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = quaternion_to_matrix_xyzw((ori.x, ori.y, ori.z, ori.w))
    transform[:3, 3] = [pos.x, pos.y, pos.z]
    return transform


class So101PoseOverlayTestClient(Node):
    def __init__(self, args):
        super().__init__("so101_pose_estimation_overlay_test_client")

        self.args = args
        self.bridge = CvBridge()
        self.pose_client = self.create_client(EstimatePose, args.service)
        self.tf_broadcaster = None if args.no_tf else TransformBroadcaster(self)

        object_ns = args.object_name.strip("/").replace("/", "_")
        overlay_topic = args.overlay_topic or f"/pose_estimation/{object_ns}/overlay_image"
        pose_topic = args.pose_topic or f"/pose_estimation/{object_ns}/pose"
        camera_info_topic = (
            args.camera_info_topic or f"/pose_estimation/{object_ns}/camera_info"
        )

        self.overlay_pub = self.create_publisher(Image, overlay_topic, 10)
        self.pose_pub = self.create_publisher(PoseStamped, pose_topic, 10)
        self.info_pub = self.create_publisher(CameraInfo, camera_info_topic, 10)

        self.latest_rgb_msg = None
        self.latest_depth_msg = None
        self.latest_info_msg = None
        self.latest_pose_msg = None
        self.latest_confidence = 0.0
        self.pending_request = False
        self.sent_once = False
        self.reported_ready = False

        self.create_subscription(Image, args.rgb_topic, self.rgb_callback, qos_profile_sensor_data)
        self.create_subscription(Image, args.depth_topic, self.depth_callback, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, args.info_topic, self.info_callback, qos_profile_sensor_data)

        self.request_timer = self.create_timer(args.request_period, self.request_pose)
        self.publish_timer = self.create_timer(args.publish_period, self.publish_overlay)

        self.get_logger().info(f"Object: {args.object_name}")
        self.get_logger().info(f"Pose service: {args.service}")
        self.get_logger().info(f"RGB/depth/info: {args.rgb_topic}, {args.depth_topic}, {args.info_topic}")
        self.get_logger().info(f"Overlay image topic: {overlay_topic}")
        self.get_logger().info(f"Pose topic: {pose_topic}")
        self.get_logger().info(f"Camera info topic: {camera_info_topic}")

    def rgb_callback(self, msg):
        self.latest_rgb_msg = msg
        self.log_when_ready()

    def depth_callback(self, msg):
        self.latest_depth_msg = msg
        self.log_when_ready()

    def info_callback(self, msg):
        self.latest_info_msg = msg
        self.log_when_ready()

    def log_when_ready(self):
        if self.reported_ready:
            return
        if (
            self.latest_rgb_msg is not None
            and self.latest_depth_msg is not None
            and self.latest_info_msg is not None
        ):
            self.reported_ready = True
            self.get_logger().info("Alice camera data is ready.")

    def request_pose(self):
        if self.args.once and self.sent_once:
            return
        if self.pending_request:
            return
        if (
            self.latest_rgb_msg is None
            or self.latest_depth_msg is None
            or self.latest_info_msg is None
        ):
            self.get_logger().info("Waiting for RGB, depth, and camera_info before requesting pose.")
            return
        if not self.pose_client.wait_for_service(timeout_sec=self.args.service_timeout):
            self.get_logger().warn(f"Pose estimation service is not available: {self.args.service}")
            return

        try:
            rgb = self.bridge.imgmsg_to_cv2(self.latest_rgb_msg, desired_encoding="rgb8")
            depth = self.depth_msg_to_meters(self.latest_depth_msg)
        except Exception as exc:
            self.get_logger().error(f"Failed to convert camera images: {exc}")
            return

        request = EstimatePose.Request()
        request.object_name = self.args.object_name
        request.rgb = self.bridge.cv2_to_imgmsg(rgb, encoding="rgb8")
        request.rgb.header = deepcopy(self.latest_rgb_msg.header)
        request.depth = self.bridge.cv2_to_imgmsg(depth, encoding="32FC1")
        request.depth.header = deepcopy(self.latest_depth_msg.header)
        request.info = deepcopy(self.latest_info_msg)

        self.pending_request = True
        self.sent_once = True
        self.get_logger().info(f"Requesting pose for {self.args.object_name}")
        future = self.pose_client.call_async(request)
        future.add_done_callback(self.pose_response_callback)

    def depth_msg_to_meters(self, msg):
        if msg.encoding == "16UC1":
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1").astype(np.float32) / 1000.0
        if msg.encoding == "32FC1":
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding="32FC1").astype(np.float32)
        if msg.encoding == "mono16":
            return self.bridge.imgmsg_to_cv2(msg, desired_encoding="mono16").astype(np.float32) / 1000.0

        self.get_logger().warn(
            f"Depth encoding {msg.encoding} is not explicitly handled; trying passthrough."
        )
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        depth = depth.astype(np.float32)
        if depth.size and np.nanmax(depth) > 20.0:
            depth /= 1000.0
        return depth

    def pose_response_callback(self, future):
        self.pending_request = False
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Pose service call failed: {exc}")
            return

        if not response.object_found:
            self.latest_pose_msg = None
            self.latest_confidence = response.confidence
            self.get_logger().warn(
                f"{self.args.object_name} was not found. Confidence={response.confidence:.3f}"
            )
            return

        self.latest_pose_msg = deepcopy(response.pose)
        self.latest_confidence = response.confidence
        self.get_logger().info(
            "Estimated pose "
            f"frame={response.pose.header.frame_id} "
            f"xyz=({response.pose.pose.position.x:.3f}, "
            f"{response.pose.pose.position.y:.3f}, "
            f"{response.pose.pose.position.z:.3f}) "
            f"quat=({response.pose.pose.orientation.x:.3f}, "
            f"{response.pose.pose.orientation.y:.3f}, "
            f"{response.pose.pose.orientation.z:.3f}, "
            f"{response.pose.pose.orientation.w:.3f}) "
            f"confidence={response.confidence:.3f}"
        )
        self.publish_tf()

    def publish_tf(self):
        if self.tf_broadcaster is None or self.latest_pose_msg is None:
            return

        pose = self.latest_pose_msg.pose
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = (
            self.latest_pose_msg.header.frame_id or self.latest_info_msg.header.frame_id
        )
        transform.child_frame_id = self.args.tf_child_frame or self.args.object_name
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.tf_broadcaster.sendTransform(transform)

    def publish_overlay(self):
        if self.latest_rgb_msg is None or self.latest_info_msg is None:
            return

        try:
            rgb = self.bridge.imgmsg_to_cv2(self.latest_rgb_msg, desired_encoding="rgb8")
        except Exception as exc:
            self.get_logger().error(f"Failed to convert RGB image for overlay: {exc}")
            return

        vis_bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if self.latest_pose_msg is not None:
            self.draw_pose_cube(vis_bgr, self.latest_pose_msg.pose, self.latest_info_msg)
            self.publish_tf()
            pose_msg = deepcopy(self.latest_pose_msg)
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            self.pose_pub.publish(pose_msg)

        cv2.putText(
            vis_bgr,
            f"{self.args.object_name} conf={self.latest_confidence:.2f}",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.75,
            (255, 255, 255),
            2,
            cv2.LINE_AA,
        )

        overlay_msg = self.bridge.cv2_to_imgmsg(vis_bgr, encoding="bgr8")
        overlay_msg.header = deepcopy(self.latest_rgb_msg.header)
        overlay_msg.header.stamp = self.get_clock().now().to_msg()
        self.overlay_pub.publish(overlay_msg)

        info_msg = deepcopy(self.latest_info_msg)
        info_msg.header.stamp = overlay_msg.header.stamp
        self.info_pub.publish(info_msg)

    def draw_pose_cube(self, image_bgr, pose, camera_info):
        camera_t_object = pose_to_matrix(pose)
        camera_t_object[:3, 3] += camera_t_object[:3, :3] @ np.array(
            self.args.cube_offset, dtype=np.float64
        )

        sx, sy, sz = self.args.cube_size
        corners_obj = np.array(
            [
                [-sx / 2, -sy / 2, -sz / 2],
                [sx / 2, -sy / 2, -sz / 2],
                [sx / 2, sy / 2, -sz / 2],
                [-sx / 2, sy / 2, -sz / 2],
                [-sx / 2, -sy / 2, sz / 2],
                [sx / 2, -sy / 2, sz / 2],
                [sx / 2, sy / 2, sz / 2],
                [-sx / 2, sy / 2, sz / 2],
            ],
            dtype=np.float64,
        )

        corners_cam = (
            camera_t_object[:3, :3] @ corners_obj.T + camera_t_object[:3, 3:4]
        ).T
        camera_k = np.array(camera_info.k).reshape(3, 3)
        pixels = self.project_points(corners_cam, camera_k)
        if pixels is None:
            return

        edges = (
            (0, 1), (1, 2), (2, 3), (3, 0),
            (4, 5), (5, 6), (6, 7), (7, 4),
            (0, 4), (1, 5), (2, 6), (3, 7),
        )
        for start, end in edges:
            cv2.line(
                image_bgr,
                tuple(pixels[start]),
                tuple(pixels[end]),
                (0, 255, 255),
                2,
                cv2.LINE_AA,
            )

        center_px = self.project_points(camera_t_object[:3, 3].reshape(1, 3), camera_k)
        if center_px is not None:
            center = tuple(center_px[0])
            cv2.circle(image_bgr, center, 5, (0, 0, 255), -1, cv2.LINE_AA)
            self.draw_axes(image_bgr, camera_t_object, camera_k, center)

    def draw_axes(self, image_bgr, camera_t_object, camera_k, center):
        axis_len = max(self.args.cube_size) * 0.75
        axes_obj = np.array(
            [
                [0.0, 0.0, 0.0],
                [axis_len, 0.0, 0.0],
                [0.0, axis_len, 0.0],
                [0.0, 0.0, axis_len],
            ],
            dtype=np.float64,
        )
        axes_cam = (
            camera_t_object[:3, :3] @ axes_obj.T + camera_t_object[:3, 3:4]
        ).T
        axis_pixels = self.project_points(axes_cam, camera_k)
        if axis_pixels is None:
            return

        colors = ((0, 0, 255), (0, 255, 0), (255, 0, 0))
        for pixel, color in zip(axis_pixels[1:], colors):
            cv2.line(image_bgr, center, tuple(pixel), color, 3, cv2.LINE_AA)

    def project_points(self, points_cam, camera_k):
        if np.any(points_cam[:, 2] <= 1e-6):
            self.get_logger().warn("Pose cube is behind or too close to the camera; skipping overlay.")
            return None

        projected = (camera_k @ points_cam.T).T
        pixels = projected[:, :2] / projected[:, 2:3]
        if not np.all(np.isfinite(pixels)):
            return None

        h, w = self.latest_rgb_msg.height, self.latest_rgb_msg.width
        pixels[:, 0] = np.clip(pixels[:, 0], -2 * w, 3 * w)
        pixels[:, 1] = np.clip(pixels[:, 1], -2 * h, 3 * h)
        return np.round(pixels).astype(np.int32)


def main(argv=None):
    args, ros_args = parse_args(sys.argv[1:] if argv is None else argv)
    rclpy.init(args=ros_args)
    node = So101PoseOverlayTestClient(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
