"""Score tracking and landing against Gazebo's true drone position.

    python3 tools/eval_landing.py out.csv [seconds]    # record while flying, then report
    python3 tools/eval_landing.py --report out.csv     # report on an earlier recording

Records, at 20 Hz of simulation time, where the drone really is relative to the
marker (from Gazebo) and which state landing_node is in (from /landing/state).
Run it in the container with the simulator and landing_node running.

Report, per run:
  track   horizontal distance from the marker while in the track state: mean, RMS,
          worst, the average horizontal speed (low = holding, not oscillating) and
          the longest unbroken stretch within 20 cm
  landing horizontal distance from the marker centre once it has touched down
"""
import argparse
import csv
import math
import threading
import time

MODEL = 'x500_mono_cam_down_0'
MARKER = (0.0, 0.0, 0.001)   # arucotag position in the world (ENU)
BASE_LINK_HEIGHT = 0.24      # base_link above the model origin
COLUMNS = ['t', 'state', 'north', 'east', 'height']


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
        for pose in msg.pose:
            if pose.name == MODEL:
                p, q = pose.position, pose.orientation
                # base_link is 0.24 m up the model's own z axis
                zx = 2 * (q.x * q.z + q.w * q.y)
                zy = 2 * (q.y * q.z - q.w * q.x)
                zz = 1 - 2 * (q.x * q.x + q.y * q.y)
                east = p.x + BASE_LINK_HEIGHT * zx - MARKER[0]
                north = p.y + BASE_LINK_HEIGHT * zy - MARKER[1]
                height = p.z + BASE_LINK_HEIGHT * zz - MARKER[2]
                with lock:
                    writer.writerow([f'{t:.2f}', state[0], f'{north:.4f}', f'{east:.4f}', f'{height:.4f}'])
                last_t[0] = t
                return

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


def report(path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        r['t'], r['north'], r['east'], r['height'] = (
            float(r['t']), float(r['north']), float(r['east']), float(r['height']))
    # A run starts when landing_node starts flying (engage, or takeoff if the short
    # engage state wasn't sampled) after being idle or finished.
    idle = ('none', 'wait_position', 'done', 'failed')
    runs, current = [], None
    for prev, r in zip([None] + rows, rows):
        if r['state'] in ('engage', 'takeoff') and (prev is None or prev['state'] in idle):
            current = []
            runs.append(current)
        if current is not None:
            current.append(r)
    print(f'{len(runs)} run(s) in {path}')
    landings = []
    for i, run in enumerate(runs, 1):
        states = []
        for r in run:
            if not states or states[-1] != r['state']:
                states.append(r['state'])
        print(f'\nrun {i}: ' + ' > '.join(s for s in states if s != 'none'))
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
        done = [r for r in run if r['state'] == 'done']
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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('seconds', nargs='?', type=float, default=1e9)
    ap.add_argument('--report', action='store_true', help='only report on an existing file')
    args = ap.parse_args()
    if not args.report:
        record(args.csv, args.seconds)
    report(args.csv)


if __name__ == '__main__':
    main()
