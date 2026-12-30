"""ROS side of the landing system: subscriptions and publishers only.

The decisions live in controller.py; this node feeds it PX4's state and the
marker position (from marker_node) at 20 Hz, and sends back what it asks for.

    ros2 run vision_landing landing_node --ros-args -p mode:=land -p use_sim_time:=true

Every setting of MissionController is a parameter of the same name (except goto_yaw,
given here in degrees as goto_yaw_deg), and every setting of MarkerEstimator is one
under `filter.`, e.g. -p filter.still_speed:=0.3. config/landing.yaml lists them all.

Timing (timeouts, hold times, how old a marker sighting is) runs on the node's ROS
clock. With use_sim_time:=true that is Gazebo's simulation time (bridged on /clock by
camera.launch.py), which is what the vision modes need. PX4's own timestamps are no
good for this: the DDS agent shifts them onto the real clock in jumps of seconds.
"""
import inspect
import math

import rclpy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLandDetected, VehicleLocalPosition, VehicleStatus)
from rclpy.clock import Clock, ClockType
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from vision_landing.controller import VISION_STATES, MissionController, State, Telemetry
from vision_landing.estimator import MarkerEstimator
from vision_landing.qos import PX4_QOS, STATE_QOS

RATE_HZ = 20.0  # PX4 leaves offboard if the stream drops below 2 Hz


class LandingNode(Node):
    def __init__(self):
        super().__init__('landing_node')
        def p(name, default):
            # dynamic_typing lets `-p takeoff_altitude:=5` work, not only `5.0`
            value = self.declare_parameter(
                name, default, ParameterDescriptor(dynamic_typing=True)).value
            return float(value) if isinstance(default, float) else value

        def settings(cls, prefix='', skip=()):
            """A parameter for each keyword argument of cls, defaulting to cls's default."""
            return {name: p(prefix + name, arg.default)
                    for name, arg in inspect.signature(cls.__init__).parameters.items()
                    if name != 'self' and name not in skip and arg.default is not None}

        self.controller = MissionController(
            goto_yaw=math.radians(p('goto_yaw_deg', 0.0)),
            hover_seconds=p('hover_seconds', 2.0),
            **settings(MissionController, skip=('goto_yaw', 'hover_seconds')))
        self.estimator = MarkerEstimator(**settings(MarkerEstimator, prefix='filter.'))
        self.tel = Telemetry()
        self.last_state = None
        self.wall_clock = Clock(clock_type=ClockType.SYSTEM_TIME)  # for PX4 message stamps

        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self.on_local_position, STATE_QOS)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                                 self.on_status, STATE_QOS)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                                 self.on_land_detected, STATE_QOS)
        self.create_subscription(PointStamped, '/marker/position_ned', self.on_marker, 10)
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', PX4_QOS)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', PX4_QOS)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', PX4_QOS)
        self.state_pub = self.create_publisher(String, '/landing/state', 10)

        self.create_timer(1.0 / RATE_HZ, self.tick)
        sim = self.get_parameter('use_sim_time').value
        self.get_logger().info(f'Clock: {"simulation (/clock)" if sim else "real time"}. '
                               'Waiting for PX4 position...')
        if self.controller.mode != 'waypoint' and not sim:
            self.get_logger().warning('Vision modes should run with -p use_sim_time:=true')

    # -- PX4 -> controller ------------------------------------------------

    def on_local_position(self, msg):
        self.tel.x, self.tel.y, self.tel.z = msg.x, msg.y, msg.z
        self.tel.vx, self.tel.vy, self.tel.vz = msg.vx, msg.vy, msg.vz
        self.tel.heading = msg.heading
        self.tel.position_valid = msg.xy_valid and msg.z_valid

    def on_status(self, msg):
        self.tel.armed = msg.arming_state == VehicleStatus.ARMING_STATE_ARMED
        self.tel.offboard = msg.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def on_land_detected(self, msg):
        self.tel.landed = msg.landed

    def on_marker(self, msg):
        now = self.now()
        if now is None:
            return
        # When the measurement is from (marker_node stamps it with the time of the drone
        # position it used). Fall back to now if the clocks don't match.
        taken = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        t = taken if 0.0 <= now - taken < 1.0 else now
        self.estimator.update(t, (msg.point.x, msg.point.y, msg.point.z))

    # -- controller -> PX4 ------------------------------------------------

    def tick(self):
        now = self.now()
        if now is None:
            return
        position, velocity = self.estimator.predict(now)
        self.tel.marker = None if position is None else tuple(float(v) for v in position)
        self.tel.marker_velocity = None if velocity is None else tuple(float(v) for v in velocity)
        self.tel.marker_age = self.estimator.age(now)
        out = self.controller.step(now, self.tel)
        self.log_progress()
        self.state_pub.publish(String(data=self.controller.state.value))

        if out.setpoint is not None:
            x, y, z, yaw = out.setpoint
            velocity = list(out.velocity) if out.velocity else [math.nan] * 3
            by_position = all(math.isfinite(v) for v in (x, y, z))
            # The mode message doubles as the heartbeat PX4 requires.
            self.mode_pub.publish(OffboardControlMode(
                timestamp=self.stamp(), position=by_position, velocity=not by_position))
            self.setpoint_pub.publish(TrajectorySetpoint(
                timestamp=self.stamp(), position=[x, y, z],
                velocity=velocity, acceleration=[math.nan] * 3, yaw=yaw))

        for name in out.commands:
            if name == 'offboard':
                # custom mode 1 = main mode 6 (offboard) in PX4's encoding
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
            elif name == 'arm':
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
            elif name == 'land':
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            elif name == 'disarm':
                # param2 = 21196 forces the disarm (PX4's magic number)
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                  param1=0.0, param2=21196.0)

        if self.controller.settled:
            if self.controller.state is State.DONE and self.controller.reason:
                self.get_logger().warning(f'Mission ended: {self.controller.reason}')
            elif self.controller.state is State.DONE:
                self.get_logger().info('Mission complete, landed.')
            else:
                self.get_logger().error(f'Mission failed: {self.controller.reason}')
            rclpy.try_shutdown()

    def send_command(self, command, param1=0.0, param2=0.0):
        self.command_pub.publish(VehicleCommand(
            timestamp=self.stamp(), command=command, param1=param1, param2=param2,
            target_system=1, target_component=1, source_system=1, source_component=1,
            from_external=True))

    def now(self):
        """Seconds on the node's clock, or None while sim time hasn't started."""
        ns = self.get_clock().now().nanoseconds
        return ns / 1e9 if ns > 0 else None

    def stamp(self):
        # Real-clock microseconds: the agent converts these to PX4's time assuming so.
        return self.wall_clock.now().nanoseconds // 1000

    def log_progress(self):
        state = self.controller.state
        if state is not self.last_state:
            self.get_logger().info(f'State: {state.value}')
            self.last_state = state
        if state in (State.TAKEOFF, State.GOTO, State.LAND):
            self.get_logger().info(
                f'  x={self.tel.x:.1f} y={self.tel.y:.1f} altitude={-self.tel.z:.2f} m',
                throttle_duration_sec=1.0)
        elif state in VISION_STATES and self.tel.marker is not None:
            mn, me, md = self.tel.marker
            vn, ve, _ = self.tel.marker_velocity
            self.get_logger().info(
                f'  marker offset N={mn - self.tel.x:+.2f} E={me - self.tel.y:+.2f} m, '
                f'height {md - self.tel.z:.2f} m, moving N={vn:+.2f} E={ve:+.2f} m/s, '
                f'last seen {self.tel.marker_age:.1f} s ago',
                throttle_duration_sec=1.0)


def main():
    rclpy.init()
    try:
        rclpy.spin(LandingNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
