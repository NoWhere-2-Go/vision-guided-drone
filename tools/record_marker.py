"""Record marker detections next to PX4's state, for checking against Gazebo.

    python3 tools/record_marker.py out.csv [seconds]

Writes out.csv (one row per detection) and out.frames.csv (one stamp per camera frame,
so detection rate can be worked out).

Needs the simulator, the agent and `ros2 launch vision_landing detect.launch.py` running.
One row per detection. `stamp` is Gazebo simulation time, the same clock as Gazebo's
pose stream, so rows can be matched to ground truth exactly (see analyze_marker.py).
"""
import csv
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo

from vision_landing.qos import STATE_QOS

COLUMNS = ['stamp', 'cam_x', 'cam_y', 'cam_z', 'ned_n', 'ned_e', 'ned_d',
           'px4_n', 'px4_e', 'px4_d', 'qw', 'qx', 'qy', 'qz']


class Recorder(Node):
    def __init__(self, writer, frames_writer):
        super().__init__('record_marker')
        self.writer = writer
        self.frames_writer = frames_writer
        self.position = [float('nan')] * 3
        self.attitude = [float('nan')] * 4
        self.ned = [float('nan')] * 3
        self.rows = 0
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 lambda m: setattr(self, 'position', [m.x, m.y, m.z]), STATE_QOS)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 lambda m: setattr(self, 'attitude', list(m.q)), STATE_QOS)
        self.create_subscription(PointStamped, '/marker/position_ned', self.on_ned, 10)
        # camera_info is published once per frame, so it counts frames cheaply
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_frame, 50)
        self.create_subscription(PoseStamped, '/marker/pose_camera', self.on_camera, 10)

    def on_frame(self, msg):
        self.frames_writer.writerow([f'{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9:.4f}'])

    def on_ned(self, msg):
        self.ned = [msg.point.x, msg.point.y, msg.point.z]

    def on_camera(self, msg):  # published just before the matching NED point
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.position
        self.writer.writerow([f'{stamp:.4f}', p.x, p.y, p.z, *self.ned, *self.position, *self.attitude])
        self.ned = [float('nan')] * 3
        self.rows += 1


def main():
    path = sys.argv[1]
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 1e9
    rclpy.init()
    frames_path = path.replace('.csv', '') + '.frames.csv'
    with open(path, 'w', newline='') as f, open(frames_path, 'w', newline='') as ff:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        frames_writer = csv.writer(ff)
        frames_writer.writerow(['stamp'])
        node = Recorder(writer, frames_writer)
        end = time.time() + seconds
        try:
            while time.time() < end and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.2)
                f.flush()
                ff.flush()
        except KeyboardInterrupt:
            pass
    print(f'{node.rows} rows -> {path}')


if __name__ == '__main__':
    main()
