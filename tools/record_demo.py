"""Record the drone's camera view (with the detection drawn on it) as a GIF.

    python3 tools/record_demo.py demo.gif

Run it in the container with marker_node and landing_node running. Recording starts
when landing_node starts searching and stops 2 s after touchdown, when the images stop
(landing.launch.py shuts down at touchdown), after --seconds, or on Ctrl+C.
Keeps one frame in --every (default 4: 5 per simulated second), shrunk to --width
pixels, and plays them at 10 frames a second, so the GIF runs at twice real speed.
"""
import argparse
import signal
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from PIL import Image as PILImage
from sensor_msgs.msg import Image
from std_msgs.msg import String

START = ('search', 'approach', 'track', 'descend', 'final', 'lost')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('gif')
    ap.add_argument('--every', type=int, default=4)
    ap.add_argument('--width', type=int, default=320)
    ap.add_argument('--seconds', type=float, default=120.0, help='most simulated seconds to record')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('record_demo')
    bridge = CvBridge()
    state = ['none']
    frames, count = [], [0]
    times = {'start': None, 'done': None, 'last': None, 'wall': None}

    def on_state(msg):
        state[0] = msg.data

    def on_image(msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if times['start'] is None:
            if state[0] not in START:
                return
            times['start'] = t
        if state[0] == 'done' and times['done'] is None:
            times['done'] = t
        times['last'] = t
        times['wall'] = time.time()
        count[0] += 1
        if count[0] % args.every:
            return
        image = bridge.imgmsg_to_cv2(msg, 'rgb8')
        h, w = image.shape[:2]
        image = cv2.resize(image, (args.width, round(h * args.width / w)), interpolation=cv2.INTER_AREA)
        label = f'{state[0]}  t={t - times["start"]:4.1f}s'
        cv2.rectangle(image, (0, image.shape[0] - 20), (image.shape[1], image.shape[0]), (0, 0, 0), -1)
        cv2.putText(image, label, (6, image.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (255, 255, 255), 1, cv2.LINE_AA)
        frames.append(PILImage.fromarray(image))

    node.create_subscription(String, '/landing/state', on_state, 10)
    node.create_subscription(Image, '/marker/debug_image', on_image, 5)
    print('waiting for landing_node to start searching...', flush=True)
    def on_terminate(*_):
        raise KeyboardInterrupt  # stopped from outside: still save what we have

    signal.signal(signal.SIGTERM, on_terminate)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if times['done'] is not None and times['last'] - times['done'] > 2.0:
                break
            if times['start'] is not None and times['last'] - times['start'] > args.seconds:
                break
            if times['wall'] is not None and time.time() - times['wall'] > 3.0:
                break  # the camera stopped
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()
    if not frames:
        raise SystemExit('no frames recorded')
    palette = frames[len(frames) // 2].quantize(colors=64)
    frames = [f.quantize(palette=palette, dither=PILImage.Dither.NONE) for f in frames]
    frames[0].save(args.gif, save_all=True, append_images=frames[1:], duration=100, loop=0, optimize=True)
    print(f'wrote {args.gif}: {len(frames)} frames')


if __name__ == '__main__':
    main()
