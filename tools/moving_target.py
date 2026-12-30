"""Moving landing target for the aruco world: a pad with the marker on top.

    python3 tools/moving_target.py spawn                  # swap the fixed marker for the pad
    python3 tools/moving_target.py where                  # pad's offset from the drone: north east
    python3 tools/moving_target.py drive --speed 0.5 --heading 90
    python3 tools/moving_target.py drive --speed 0.5 --heading inward --start-on search --stop-on done
    python3 tools/moving_target.py stop

Run it in the container with the simulator running. `drive` turns the pad to the
heading (compass degrees: 0 north, 90 east; `inward` means towards the world's centre,
give or take --spread degrees, so repeated runs stay on the ground plane) and moves it
forward at --speed m/s, turning at --turn-rate deg/s (a circle of radius
speed / turn rate). With --start-on it waits until /landing/state reaches one of those
states before moving; with --stop-on it stops --stop-after seconds after reaching one.
"""
import argparse
import math
import os
import random
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.twist_pb2 import Twist
from gz.transport13 import Node

WORLD = 'aruco'
PAD = 'landing_pad'
DRONE = 'x500_mono_cam_down_0'
FIXED_MARKER = 'arucotag'
PAD_HEIGHT = 0.06  # centre of the 10 cm pad, 1 cm off the ground
SDF = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'landing_pad.sdf')

gz = Node()


def poses(timeout=5.0):
    """{model name: (x east, y north, z up, yaw)} for the moving models in the world."""
    got = threading.Event()
    result = {}

    def on_poses(msg):
        if got.is_set():
            return
        for p in msg.pose:
            q = p.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            result[p.name] = (p.position.x, p.position.y, p.position.z, yaw)
        got.set()

    topic = f'/world/{WORLD}/dynamic_pose/info'
    if not gz.subscribe(Pose_V, topic, on_poses) or not got.wait(timeout):
        raise SystemExit('no poses from Gazebo (is the simulator running?)')
    gz.unsubscribe(topic)
    return result


def call(service, request, request_type):
    ok, reply = gz.request(f'/world/{WORLD}/{service}', request, request_type, Boolean, 5000)
    return ok and reply.data


def set_pose(x, y, yaw):
    pose = Pose(name=PAD)
    pose.position.x, pose.position.y, pose.position.z = x, y, PAD_HEIGHT
    pose.orientation.w, pose.orientation.z = math.cos(yaw / 2), math.sin(yaw / 2)
    if not call('set_pose', pose, Pose):
        raise SystemExit('could not move the pad')


_cmd = None


def command(speed, turn_rate):
    global _cmd
    if _cmd is None:
        _cmd = gz.advertise(f'/model/{PAD}/cmd_vel', Twist)
        time.sleep(0.5)  # let the connection form, or the first message is lost
    msg = Twist()
    msg.linear.x, msg.angular.z = speed, turn_rate
    _cmd.publish(msg)


def spawn(args):
    models = poses()
    if PAD in models:
        print('pad already there')
        return
    call('remove', Entity(name=FIXED_MARKER, type=Entity.MODEL), Entity)  # fine if it's gone
    drone = models.get(DRONE, (0.0, 0.0, 0.0, 0.0))
    request = EntityFactory(sdf=open(SDF).read(), name=PAD)
    request.pose.position.x = drone[0] + args.east
    request.pose.position.y = drone[1] + args.north
    request.pose.position.z = PAD_HEIGHT
    request.pose.orientation.w = 1.0
    if not call('create', request, EntityFactory):
        raise SystemExit('could not create the pad')
    print(f'pad placed {args.north:+.1f} m north, {args.east:+.1f} m east of the drone')


def where(args):
    models = poses()
    if PAD not in models:
        raise SystemExit('no pad: run `moving_target.py spawn` first')
    pad, drone = models[PAD], models[DRONE]
    print(f'{pad[1] - drone[1]:.2f} {pad[0] - drone[0]:.2f}')


def drive(args):
    x, y, _, _ = poses()[PAD]
    if args.heading == 'inward':
        # Towards the world's centre, give or take, unless already near it.
        to_centre = math.degrees(math.atan2(-x, -y)) if math.hypot(x, y) > 5.0 else random.uniform(0, 360)
        heading = (to_centre + random.uniform(-args.spread, args.spread)) % 360
    else:
        heading = float(args.heading)
    command(0.0, 0.0)
    set_pose(x, y, math.radians(90.0 - heading))  # compass heading to Gazebo's yaw (from east)
    turn = math.radians(args.turn_rate)
    print(f'heading {heading:.0f} deg, {args.speed} m/s'
          + (f', turning {args.turn_rate} deg/s' if args.turn_rate else ''), flush=True)

    state = ['none']
    node = None
    if args.start_on or args.stop_on:
        import rclpy
        from std_msgs.msg import String
        rclpy.init()
        node = rclpy.create_node('moving_target')
        node.create_subscription(String, '/landing/state', lambda m: state.__setitem__(0, m.data), 10)

    def spin(seconds):
        if node is None:
            time.sleep(seconds)
        else:
            import rclpy
            rclpy.spin_once(node, timeout_sec=seconds)

    end = time.time() + args.timeout
    try:
        while args.start_on and state[0] not in args.start_on and time.time() < end:
            spin(0.05)
        print(f'moving (landing_node state: {state[0]})', flush=True)
        stop_at = None
        while time.time() < end:
            command(args.speed, turn)
            spin(0.1)
            if args.stop_on and stop_at is None and state[0] in args.stop_on:
                stop_at = time.time() + args.stop_after
            if stop_at is not None and time.time() >= stop_at:
                break
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(3):
            command(0.0, 0.0)
            time.sleep(0.1)
        print('stopped', flush=True)


def stop(args):
    for _ in range(3):
        command(0.0, 0.0)
        time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('spawn', help='replace the fixed marker with the pad')
    s.add_argument('--north', type=float, default=0.0, help='metres from the drone')
    s.add_argument('--east', type=float, default=3.0)
    sub.add_parser('where', help="print the pad's offset from the drone (north east)")
    d = sub.add_parser('drive', help='move the pad')
    d.add_argument('--speed', type=float, default=0.5, help='m/s')
    d.add_argument('--heading', default='0', help="compass degrees, or 'inward'")
    d.add_argument('--spread', type=float, default=60.0, help="for 'inward': random +/- degrees")
    d.add_argument('--turn-rate', type=float, default=0.0, help='deg/s, positive turns left')
    d.add_argument('--start-on', nargs='*', default=[], help='landing_node states to start moving on')
    d.add_argument('--stop-on', nargs='*', default=[], help='landing_node states to stop on')
    d.add_argument('--stop-after', type=float, default=3.0, help='seconds after a --stop-on state')
    d.add_argument('--timeout', type=float, default=300.0, help='stop after this many seconds anyway')
    sub.add_parser('stop', help='stop the pad')
    args = ap.parse_args()
    {'spawn': spawn, 'where': where, 'drive': drive, 'stop': stop}[args.cmd](args)


if __name__ == '__main__':
    main()
