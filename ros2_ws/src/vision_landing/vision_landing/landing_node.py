"""ROS side of the landing system: subscriptions and publishers only.

The decisions live in controller.py; this node feeds it PX4's state at 20 Hz
and sends back what it asks for.
"""
import math

import rclpy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from vision_landing.controller import MissionController, State, Telemetry

# PX4 publishes best-effort; the default (reliable) subscriber receives nothing.
PX4_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
# For reading PX4 state: volatile, so a restarted node never sees a stale message
# the DDS agent kept from a previous flight. PX4 republishes these continuously.
STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
RATE_HZ = 20.0  # PX4 leaves offboard if the stream drops below 2 Hz


class LandingNode(Node):
    def __init__(self):
        super().__init__('landing_node')
        self.controller = MissionController(
            takeoff_altitude=self.declare_parameter('takeoff_altitude', 5.0).value,
            goto_north=self.declare_parameter('goto_north', 5.0).value,
            goto_east=self.declare_parameter('goto_east', 0.0).value,
        )
        self.tel = Telemetry()
        self.last_state = None
        self.px4_time = None  # seconds, PX4's clock (simulation time in SITL)

        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_local_position, STATE_QOS)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                                 self.on_status, STATE_QOS)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                                 self.on_land_detected, STATE_QOS)
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)

        self.create_timer(1.0 / RATE_HZ, self.tick)
        self.get_logger().info('Waiting for PX4 position...')

    # -- PX4 -> controller ------------------------------------------------

    def on_local_position(self, msg):
        self.tel.x, self.tel.y, self.tel.z = msg.x, msg.y, msg.z
        self.tel.heading = msg.heading
        self.tel.position_valid = msg.xy_valid and msg.z_valid
        self.px4_time = msg.timestamp / 1e6

    def on_status(self, msg):
        self.tel.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.tel.offboard = msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def on_land_detected(self, msg):
        self.tel.landed = msg.landed

    # -- controller -> PX4 ------------------------------------------------

    def tick(self):
        if self.px4_time is None:
            return
        # Timeouts and hold times run on PX4's clock, so a slow simulator can't trip them.
        out = self.controller.step(self.px4_time, self.tel)
        self.log_progress()

        if out.setpoint is not None:
            # The mode message doubles as the heartbeat PX4 requires.
            self.mode_pub.publish(OffboardControlMode(timestamp=self.stamp(), position=True))
            x, y, z, yaw = out.setpoint
            self.setpoint_pub.publish(TrajectorySetpoint(
                timestamp=self.stamp(), position=[x, y, z],
                velocity=[math.nan] * 3, acceleration=[math.nan] * 3, yaw=yaw))

        for name in out.commands:
            if name == 'offboard':
                # custom mode 1 = main mode 6 (offboard) in PX4's encoding
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            elif name == 'arm':
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            elif name == 'land':
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

        if self.controller.finished:
            if self.controller.state is State.DONE:
                self.get_logger().info('Mission complete, landed.')
            else:
                self.get_logger().error(f'Mission failed: {self.controller.reason}')
            rclpy.try_shutdown()

    def send_command(self, command, param1=0.0, param2=0.0):
        self.command_pub.publish(VehicleCommand(
            timestamp=self.stamp(), command=command, param1=param1, param2=param2,
            target_system=1, target_component=1, source_system=1, source_component=1,
            from_external=True))

    def stamp(self):
        return self.get_clock().now().nanoseconds // 1000  # microseconds

    def log_progress(self):
        state = self.controller.state
        if state is not self.last_state:
            self.get_logger().info(f'State: {state.value}')
            self.last_state = state
        if state in (State.TAKEOFF, State.GOTO, State.LAND):
            self.get_logger().info(
                f'  x={self.tel.x:.1f} y={self.tel.y:.1f} altitude={-self.tel.z:.2f} m',
                throttle_duration_sec=1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(LandingNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
