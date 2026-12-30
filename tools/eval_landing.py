"""Score tracking and landing against Gazebo's true drone position.

    python3 tools/eval_landing.py out.csv [seconds]    # record while flying, then report
    python3 tools/eval_landing.py --report out.csv [more.csv ...]   # report on earlier recordings

Records, at 20 Hz of simulation time, where the drone really is relative to the
marker (from Gazebo) and which state landing_node is in (from /landing/state).
Run it in the container with the simulator and landing_node running. The marker is
the fixed one at the world's origin, or the moving pad (tools/moving_target.py) when
that is in the world.

Report, per run:
  track   horizontal distance from the marker while in the track state: mean, RMS,
          worst, the average horizontal speed (low = holding, not oscillating) and
          the longest unbroken stretch within 20 cm
  descend horizontal distance from the marker while coming down; for a moving target
          also how far ahead of it (along its direction of travel) and to its left
          the drone was on average
  landing horizontal distance from the marker centre once it has touched down, and
          for a moving target the distance at the moment it was declared down
"""
import argparse
import csv
import math
import threading
import time

MODEL = 'x500_mono_cam_down_0'
MARKER = (0.0, 0.0, 0.001)   # arucotag position in the world (ENU)
PAD = 'landing_pad'
PAD_TOP = 0.0505             # marker above the pad's centre
BASE_LINK_HEIGHT = 0.24      # base_link above the model origin
# north/east/height: drone relative to the marker. The rest: world positions, for plots.
COLUMNS = ['t', 'state', 'north', 'east', 'height',
           'drone_north', 'drone_east', 'marker_north', 'marker_east']


def record(path, seconds):
    import rclpy
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    from std_msgs.msg import String

    lock = threading.Lock()
    state = ['none']
    last_t = [-1.0]
    f = open(path, 'w', newline='')
    writer = csv.writer(f)
    writer.writerow(COLUMNS)

    def on_poses(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        if t - last_t[0] < 0.05:
            return
        drone, marker = None, MARKER
        for pose in msg.pose:
            p = pose.position
            if pose.name == PAD:
                marker = (p.x, p.y, p.z + PAD_TOP)
            elif pose.name == MODEL:
                q = pose.orientation
                # base_link is 0.24 m up the model's own z axis
                zx = 2 * (q.x * q.z + q.w * q.y)
                zy = 2 * (q.y * q.z - q.w * q.x)
                zz = 1 - 2 * (q.x * q.x + q.y * q.y)
                drone = (p.x + BASE_LINK_HEIGHT * zx, p.y + BASE_LINK_HEIGHT * zy,
                         p.z + BASE_LINK_HEIGHT * zz)
        if drone is None:
            return
        east, north, height = (d - m for d, m in zip(drone, marker))
        with lock:
            writer.writerow([f'{t:.2f}', state[0], f'{north:.4f}', f'{east:.4f}', f'{height:.4f}',
                             f'{drone[1]:.4f}', f'{drone[0]:.4f}', f'{marker[1]:.4f}', f'{marker[0]:.4f}'])
        last_t[0] = t

    gz = GzNode()
    if not gz.subscribe(Pose_V, '/world/aruco/dynamic_pose/info', on_poses):
        raise SystemExit('could not subscribe to Gazebo poses (is the simulator running?)')

    rclpy.init()
    node = rclpy.create_node('eval_landing')
    node.create_subscription(String, '/landing/state', lambda m: state.__setitem__(0, m.data), 10)
    end = time.time() + seconds
    try:
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            with lock:
                f.flush()
    except KeyboardInterrupt:
        pass
    with lock:
        f.close()
    rclpy.try_shutdown()


def split_runs(rows):
    """A run starts when landing_node starts flying (engage, or takeoff if the short
    engage state wasn't sampled) after being idle or finished."""
    idle = ('none', 'wait_position', 'done', 'failed')
    runs, current = [], None
    for prev, r in zip([None] + rows, rows):
        if r['state'] in ('engage', 'takeoff') and (prev is None or prev['state'] in idle):
            current = []
            runs.append(current)
        if current is not None:
            current.append(r)
    return runs


def report(paths):
    runs = []
    for path in paths:  # a run never spans two files
        rows = list(csv.DictReader(open(path)))
        for r in rows:
            for k in r:
                if k != 'state' and r[k] not in (None, ''):
                    r[k] = float(r[k])
        runs += split_runs(rows)
    print(f'{len(runs)} run(s) in {", ".join(paths)}')
    landings = []
    for i, run in enumerate(runs, 1):
        states = []
        for r in run:
            if not states or states[-1] != r['state']:
                states.append(r['state'])
        print(f'\nrun {i}: ' + ' > '.join(s for s in states if s != 'none'))
        speed = target_speed(run)
        if speed is not None and speed > 0.05:
            print(f'  target moving at {speed:.2f} m/s on average while the drone was over it')
        track = [r for r in run if r['state'] == 'track']
        if len(track) > 10:
            d = [math.hypot(r['north'], r['east']) for r in track]
            speeds = [math.hypot(b['north'] - a['north'], b['east'] - a['east']) / max(b['t'] - a['t'], 1e-3)
                      for a, b in zip(track, track[1:])]
            longest, start = 0.0, None
            for r, dist in zip(track, d):
                if dist <= 0.20:
                    start = r['t'] if start is None else start
                    longest = max(longest, r['t'] - start)
                else:
                    start = None
            print(f'  track: {track[-1]["t"] - track[0]["t"]:.1f} s, distance from marker: '
                  f'mean {sum(d) / len(d):.3f}  rms {math.sqrt(sum(x * x for x in d) / len(d)):.3f}  '
                  f'worst {max(d):.3f} m; mean speed {sum(speeds) / len(speeds):.3f} m/s; '
                  f'longest stretch within 20 cm {longest:.1f} s')
        descend = [math.hypot(r['north'], r['east']) for r in run if r['state'] == 'descend']
        if descend:
            print(f'  descend: {len(descend) / 20:.1f} s, distance from marker: mean '
                  f'{sum(descend) / len(descend):.3f}  worst {max(descend):.3f} m')
            offset = travel_offset([r for r in run if r['state'] == 'descend'])
            if speed is not None and speed > 0.05 and offset:
                print(f'  while descending the drone was on average {offset[0]:+.3f} m ahead of the '
                      f'marker and {offset[1]:+.3f} m to its left')
        done = [r for r in run if r['state'] == 'done']
        if done and speed is not None and speed > 0.05:
            d0 = math.hypot(done[0]['north'], done[0]['east'])
            print(f'  declared down {d0:.3f} m from the marker centre')
        after = [r for r in done if r['t'] - done[0]['t'] >= 1.0] if done else []
        if after:
            settled = after[: max(1, len(after) // 2)]
            n = sum(r['north'] for r in settled) / len(settled)
            e = sum(r['east'] for r in settled) / len(settled)
            d = math.hypot(n, e)
            landings.append(d)
            print(f'  landed {d:.3f} m from the marker centre (north {n:+.3f}, east {e:+.3f}),'
                  f' height {settled[0]["height"]:.2f} m')
        elif 'done' not in states:
            print('  did not finish')
    if landings:
        within = sum(d <= 0.20 for d in landings)
        print(f'\nlandings within 20 cm: {within} of {len(landings)}; '
              f'distances (m): {", ".join(f"{d:.3f}" for d in landings)}')


def target_speed(run):
    """Mean speed of the marker over the vision states, or None for the old format."""
    rows = [r for r in run if r['state'] in ('approach', 'track', 'descend', 'final')
            and isinstance(r.get('marker_north'), float)]
    if len(rows) < 2 or rows[-1]['t'] <= rows[0]['t']:
        return None
    path = sum(math.hypot(b['marker_north'] - a['marker_north'], b['marker_east'] - a['marker_east'])
               for a, b in zip(rows, rows[1:]))
    return path / (rows[-1]['t'] - rows[0]['t'])


def travel_offset(rows, window=10):
    """Mean offset of the drone (ahead, left) relative to the marker's direction of travel."""
    along, left = [], []
    for a, b in zip(rows, rows[window:]):
        vn, ve = b['marker_north'] - a['marker_north'], b['marker_east'] - a['marker_east']
        moved = math.hypot(vn, ve)
        if moved < 0.01:
            continue
        un, ue = vn / moved, ve / moved
        along.append(b['north'] * un + b['east'] * ue)
        left.append(b['north'] * ue - b['east'] * un)  # left of (un, ue), seen from above, is (ue, -un)
    if not along:
        return None
    return sum(along) / len(along), sum(left) / len(left)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv', nargs='+', help='file to record to, or with --report files to read')
    ap.add_argument('--report', action='store_true', help='only report on existing files')
    args = ap.parse_args()
    if args.report:
        report(args.csv)
        return
    path, *rest = args.csv
    if len(rest) > 1:
        ap.error('give one file to record to, and optionally the seconds to record')
    record(path, float(rest[0]) if rest else 1e9)
    report([path])


if __name__ == '__main__':
    main()
