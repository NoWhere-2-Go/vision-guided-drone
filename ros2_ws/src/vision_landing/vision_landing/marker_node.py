"""Finds the landing marker in the camera image and places it in the world.

Publishes:
  /marker/pose_camera   PoseStamped   marker in the camera frame (x right, y down, z forward)
  /marker/position_ned  PointStamped  marker in PX4's local NED frame, stamped with the
                                      time of the drone position it was worked out from
  /marker/debug_image   Image         annotated frame (only built while someone subscribes)
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped, PoseStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from vision_landing.detector import MarkerDetector
from vision_landing.qos import STATE_QOS
from vision_landing.transforms import camera_to_ned, rotation_to_quat


class MarkerNode(Node):
    def __init__(self):
        super().__init__('marker_node')
        self.detector = MarkerDetector(
            marker_size=self.declare_parameter('marker_size', 0.5).value,
            marker_id=self.declare_parameter('marker_id', 0).value,
            dictionary=self.declare_parameter('dictionary', 'DICT_4X4_50').value)
        self.bridge = CvBridge()
        self.camera_matrix = None
        self.distortion = None
        self.attitude = None   # (w, x, y, z), body -> NED
        self.position = None   # drone in local NED
        self.position_stamp = None  # when it arrived, on this node's clock
        self.seen = 0
        self.frames = 0

        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, 1)
        # Depth 1: if we fall behind, skip to the newest frame instead of queueing.
        self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 self.on_attitude, STATE_QOS)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_position, STATE_QOS)
        self.pose_pub = self.create_publisher(PoseStamped, '/marker/pose_camera', 10)
        self.ned_pub = self.create_publisher(PointStamped, '/marker/position_ned', 10)
        self.debug_pub = self.create_publisher(Image, '/marker/debug_image', 1)
        self.create_timer(2.0, self.report)

    def on_camera_info(self, msg):
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.array(msg.d, dtype=np.float64) if len(msg.d) else None

    def on_attitude(self, msg):
        self.attitude = np.array(msg.q, dtype=np.float64)

    def on_position(self, msg):
        if msg.xy_valid and msg.z_valid:
            self.position = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
            self.position_stamp = self.get_clock().now().to_msg()

    def on_image(self, msg):
        if self.camera_matrix is None:
            return
        self.frames += 1
        gray = self.bridge.imgmsg_to_cv2(msg, 'mono8')
        detection = self.detector.detect(gray, self.camera_matrix, self.distortion)

        ned = None
        if detection is not None:
            self.seen += 1
            self.publish_camera_pose(msg.header, detection)
            if self.attitude is not None and self.position is not None:
                ned = camera_to_ned(detection.tvec, self.attitude, self.position)
                point = PointStamped()
                # The marker is placed relative to the drone's latest position, not where
                # the drone was when the image was taken. When the drone moves with the
                # marker, the result describes the marker at that position's time.
                point.header.stamp = self.position_stamp
                point.header.frame_id = 'local_ned'
                point.point.x, point.point.y, point.point.z = (float(v) for v in ned)
                self.ned_pub.publish(point)

        if self.debug_pub.get_subscription_count() > 0:
            self.publish_debug(msg, detection, ned)

    def publish_camera_pose(self, header, detection):
        pose = PoseStamped()
        pose.header = header
        pose.header.frame_id = 'camera_optical'
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
            float(v) for v in detection.tvec)
        rotation, _ = cv2.Rodrigues(detection.rvec)
        w, x, y, z = rotation_to_quat(rotation)
        pose.pose.orientation.w, pose.pose.orientation.x = float(w), float(x)
        pose.pose.orientation.y, pose.pose.orientation.z = float(y), float(z)
        self.pose_pub.publish(pose)

    def publish_debug(self, msg, detection, ned):
        image = self.bridge.imgmsg_to_cv2(msg, 'bgr8').copy()
        if detection is None:
            cv2.putText(image, 'no marker', (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        else:
            self.detector.draw(image, detection, self.camera_matrix, self.distortion)
            x, y, z = detection.tvec
            cv2.putText(image, f'camera: x={x:+.2f} y={y:+.2f} z={z:.2f} m', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            if ned is not None:
                cv2.putText(image, f'NED: N={ned[0]:+.2f} E={ned[1]:+.2f} D={ned[2]:+.2f} m',
                            (10, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        out = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        out.header = msg.header
        self.debug_pub.publish(out)

    def report(self):
        if self.camera_matrix is None:
            self.get_logger().info('Waiting for /camera/camera_info...')
        else:
            self.get_logger().info(f'marker seen in {self.seen} of {self.frames} frames')
        self.seen = self.frames = 0


def main():
    rclpy.init()
    try:
        rclpy.spin(MarkerNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
