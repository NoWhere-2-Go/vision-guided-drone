"""ROS side of the landing system: subscriptions and publishers only."""
import rclpy
from px4_msgs.msg import VehicleLocalPosition
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# PX4 publishes best-effort; the default (reliable) subscriber receives nothing.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


class LandingNode(Node):
    def __init__(self):
        super().__init__('landing_node')
        self.create_subscription(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
            self.on_local_position, PX4_QOS)
        self.get_logger().info('Waiting for PX4 position...')

    def on_local_position(self, msg):
        if not msg.z_valid:
            return
        # NED frame: z points down, so altitude above the origin is -z.
        self.get_logger().info(
            f'altitude: {-msg.z:.2f} m', throttle_duration_sec=1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(LandingNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
