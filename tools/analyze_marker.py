"""Compare recorded detections with Gazebo's ground truth.

    gz topic -e -t /world/aruco/dynamic_pose/info > gz.txt      # while recording
    python3 tools/analyze_marker.py detections.csv gz.txt [--window FROM TO ...] [--by-height | --decompose]

Reports, per time window, the detection error in the camera frame (pure detector
accuracy, independent of PX4) and in local NED (detector + PX4 estimate + transforms).
"""
import argparse
import re

import numpy as np

from vision_landing.transforms import camera_to_ned, rotation_to_quat

MODEL = 'x500_mono_cam_down_0'
MARKER_WORLD = np.array([0.0, 0.0, 0.001])          # arucotag pose in the world (ENU)
CAMERA_IN_MODEL = np.array([0.0, 0.0, 0.10])        # camera_link in the model frame
R_MODEL_LINK = np.array([[0, 0, 1.0], [0, 1, 0], [-1, 0, 0]])   # pitch 90 degrees (1.5707)
R_LINK_CV = np.array([[0, 0, 1.0], [-1, 0, 0], [0, -1, 0]])     # gz camera_link -> OpenCV optical
BASE_LINK_IN_MODEL = np.array([0.0, 0.0, 0.24])
ENU_TO_NED = np.array([[0, 1.0, 0], [1, 0, 0], [0, 0, -1]])


def quat_to_rot(w, x, y, z):
    n = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def fields(block, names):
    found = dict(re.findall(r'^\s*(%s): (\S+)' % '|'.join(names), block, re.M))
    return [float(found.get(n, 0.0)) for n in names]


def read_truth(path):
    """-> stamps, camera position in world (ENU), rotation world<-optical, body position (ENU)."""
    text = open(path).read()
    stamps, cams, rots, bodies = [], [], [], []
    for msg in re.split(r'(?=^header \{)', text, flags=re.M):
        stamp = re.search(r'sec: (\d+)\s+nsec: (\d+)', msg)
        pose = re.search(r'name: "%s"(.*?)\n\}' % MODEL, msg, re.S)
        if not stamp or not pose:
            continue
        body = pose.group(1)
        pos_block = re.search(r'position \{(.*?)\}', body, re.S)
        ori_block = re.search(r'orientation \{(.*?)\}', body, re.S)
        pos = np.array(fields(pos_block.group(1), 'xyz') if pos_block else [0, 0, 0])
        x, y, z, w = fields(ori_block.group(1), ['x', 'y', 'z', 'w']) if ori_block else (0, 0, 0, 1)
        r_world_model = quat_to_rot(w, x, y, z)
        stamps.append(int(stamp.group(1)) + int(stamp.group(2)) * 1e-9)
        cams.append(pos + r_world_model @ CAMERA_IN_MODEL)
        rots.append(r_world_model @ R_MODEL_LINK @ R_LINK_CV)
        bodies.append(pos + r_world_model @ BASE_LINK_IN_MODEL)
    return np.array(stamps), np.array(cams), np.array(rots), np.array(bodies)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('gz')
    ap.add_argument('--by-height', action='store_true',
                    help='table of detection rate and camera-frame error per height band '
                         '(needs detections.frames.csv next to the csv)')
    ap.add_argument('--window', nargs=2, type=float, action='append', metavar=('FROM', 'TO'),
                    help='sim-time window to report (repeatable); default: everything')
    ap.add_argument('--decompose', action='store_true',
                    help='for a moving flight: split the marker error into PX4\'s own position '
                         'error and what is left (detection + transforms + latency)')
    args = ap.parse_args()

    rows = np.genfromtxt(args.csv, delimiter=',', names=True)
    t_truth, cam_w, rot_w, body_w = read_truth(args.gz)
    if len(t_truth) == 0:
        raise SystemExit('no ground-truth poses found for ' + MODEL)

    stamp = rows['stamp']
    nearest = np.clip(np.searchsorted(t_truth, stamp), 1, len(t_truth) - 1)
    nearest = np.where(abs(t_truth[nearest - 1] - stamp) < abs(t_truth[nearest] - stamp), nearest - 1, nearest)
    sync = abs(t_truth[nearest] - stamp)

    true_cam = np.array([rot_w[i].T @ (MARKER_WORLD - cam_w[i]) for i in nearest])
    est_cam = np.column_stack([rows['cam_x'], rows['cam_y'], rows['cam_z']])
    cam_err = est_cam - true_cam

    # PX4's NED origin differs from the world by a constant; take it from the first rows
    # (on the ground, before takeoff), so the in-flight difference is what's left.
    body_ned = np.array([ENU_TO_NED @ body_w[i] for i in nearest])
    px4 = np.column_stack([rows['px4_n'], rows['px4_e'], rows['px4_d']])
    origin = np.nanmedian((px4 - body_ned)[:10], axis=0)
    marker_ned = ENU_TO_NED @ MARKER_WORLD + origin
    est_ned = np.column_stack([rows['ned_n'], rows['ned_e'], rows['ned_d']])
    ned_err = est_ned - marker_ned
    height = (cam_w[nearest][:, 2] - MARKER_WORLD[2])

    print(f'{len(rows)} detections; ground truth matched within {np.max(sync) * 1000:.0f} ms (max)')
    if args.by_height:
        by_height(args.csv, t_truth, cam_w, stamp, height, cam_err)
        return
    if args.decompose:
        decompose(rows, stamp, nearest, rot_w, px4, body_ned, origin, marker_ned)
        return
    print(f'PX4 origin offset vs Gazebo (N, E, D): {np.round(origin, 3)}')
    for lo, hi in (args.window or [(stamp.min(), stamp.max())]):
        m = (stamp >= lo) & (stamp <= hi)
        if not m.any():
            print(f'\nwindow {lo:.0f}-{hi:.0f} s: no detections')
            continue
        print(f'\nwindow {lo:.0f}-{hi:.0f} s: {m.sum()} detections, camera height {height[m].mean():.2f} m')
        for name, err in (('camera frame error (m)', cam_err), ('NED error (m)', ned_err)):
            e = err[m]
            ok = ~np.isnan(e).any(axis=1)
            if not ok.any():
                continue
            e = e[ok]
            print(f'  {name:24s} mean {np.round(e.mean(0), 3)}  std {np.round(e.std(0), 3)}'
                  f'  worst {np.abs(e).max():.3f}  (|err| 3D: median {np.median(np.linalg.norm(e, axis=1)):.3f})')


def by_height(csv_path, t_truth, cam_w, stamp, det_height, cam_err):
    frames = np.genfromtxt(csv_path.replace('.csv', '') + '.frames.csv', delimiter=',', names=True)['stamp']
    frame_height = np.interp(frames, t_truth, cam_w[:, 2] - MARKER_WORLD[2])
    edges = [0, 1, 2, 3, 4, 5, 6, 7, 8, 10]
    print('\nheight band   frames  detected   rate   camera-frame error: mean (x, y, z)      std (x, y, z)    worst')
    for lo, hi in zip(edges, edges[1:]):
        nf = int(((frame_height >= lo) & (frame_height < hi)).sum())
        m = (det_height >= lo) & (det_height < hi)
        if nf == 0:
            continue
        line = f'{lo:3d} - {hi:<3d} m   {nf:6d}  {int(m.sum()):8d}  {m.sum() / nf:5.0%}'
        if m.sum() > 2:
            e = cam_err[m]
            line += f'   {np.round(e.mean(0), 3)}   {np.round(e.std(0), 3)}   {np.abs(e).max():.3f}'
        print(line)


def decompose(rows, stamp, nearest, rot_w, px4, body_ned, origin, marker_ned):
    est = np.column_stack([rows['ned_n'], rows['ned_e'], rows['ned_d']])
    px4_err = px4 - body_ned - origin   # PX4's own error (position estimate vs Gazebo)
    marker_err = est - marker_ned       # error of the marker position we computed
    residual = marker_err - px4_err     # what the vision side adds
    q = np.column_stack([rows['qw'], rows['qx'], rows['qy'], rows['qz']])
    w, x, y, z = q.T
    heading = np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (x * x + y * y), -1, 1)))
    speed = np.r_[0, np.linalg.norm(np.diff(px4, axis=0), axis=1) / np.maximum(np.diff(stamp), 1e-3)]

    # PX4's attitude against Gazebo's: heading error and total rotation error.
    flu_to_frd = np.diag([1.0, -1.0, -1.0])
    truth_heading = np.zeros(len(stamp))
    att_err = np.zeros(len(stamp))
    for k, i in enumerate(nearest):
        r_world_model = rot_w[i] @ R_LINK_CV.T @ R_MODEL_LINK.T
        r_truth = ENU_TO_NED @ r_world_model @ flu_to_frd          # body FRD -> NED
        r_px4 = quat_to_rot(*q[k])
        truth_heading[k] = np.degrees(np.arctan2(r_truth[1, 0], r_truth[0, 0]))
        att_err[k] = np.degrees(np.arccos(np.clip((np.trace(r_truth.T @ r_px4) - 1) / 2, -1, 1)))
    yaw_err = (heading - truth_heading + 180) % 360 - 180

    # The same detections placed in the world using Gazebo's true attitude and position
    # instead of PX4's estimates: isolates detection + frame transforms from PX4's errors.
    cam_xyz = np.column_stack([rows['cam_x'], rows['cam_y'], rows['cam_z']])
    true_marker_ned = ENU_TO_NED @ MARKER_WORLD
    true_frame_est = np.array([
        camera_to_ned(cam_xyz[k], rotation_to_quat(
            ENU_TO_NED @ (rot_w[i] @ R_LINK_CV.T @ R_MODEL_LINK.T) @ flu_to_frd), body_ned[k])
        for k, i in enumerate(nearest)])
    true_err = true_frame_est - true_marker_ned
    print(f'\n  PX4 heading error vs Gazebo: mean {yaw_err.mean():+.1f} deg, '
          f'range {yaw_err.min():+.1f} to {yaw_err.max():+.1f}; total attitude error: median {np.median(att_err):.1f} deg')
    print('\n  sim-s  heading  yawerr  tilt  speed | PX4 error N E D (m)      | marker error N E D (m)   | residual N E D (m)')
    for lo in np.arange(np.floor(stamp.min()), stamp.max(), 3.0):
        m = (stamp >= lo) & (stamp < lo + 3.0) & ~np.isnan(est).any(axis=1)
        if m.sum() < 3:
            continue
        f = lambda a: ' '.join(f'{v:+.3f}' for v in a[m].mean(0))
        print(f'  {lo:5.0f}  {np.median(heading[m]):6.0f}  {np.median(yaw_err[m]):+6.1f}  {tilt[m].max():4.1f}  {np.median(speed[m]):5.2f} | '
              f'{f(px4_err)}  | {f(marker_err)}  | {f(residual)}')
    ok = ~np.isnan(est).any(axis=1)
    r = residual[ok]
    print(f'\n  whole flight, {ok.sum()} detections:')
    print(f'    residual (vision side only): mean {np.round(r.mean(0), 3)}  std {np.round(r.std(0), 3)}'
          f'  worst {np.abs(r).max():.3f}  rms 3D {np.sqrt((r ** 2).sum(1).mean()):.3f} m')
    print(f'    marker position spread (std of the estimate itself): {np.round(est[ok].std(0), 3)}')
    print(f'    max tilt {tilt[ok].max():.1f} deg, heading range {heading[ok].min():.0f} to {heading[ok].max():.0f} deg')
    t = true_err[ok]
    print('\n  Using Gazebo\'s true attitude and position (no PX4 estimation error):')
    print(f'    marker error: mean {np.round(t.mean(0), 3)}  std {np.round(t.std(0), 3)}'
          f'  worst {np.abs(t).max():.3f}  rms 3D {np.sqrt((t ** 2).sum(1).mean()):.3f} m')
    print(f'    marker position spread (std of the estimate): {np.round(true_frame_est[ok].std(0), 3)}')
    for lo in np.arange(np.floor(stamp.min()), stamp.max(), 6.0):
        m = (stamp >= lo) & (stamp < lo + 6.0) & ok
        if m.sum() >= 3:
            print(f'      {lo:4.0f}-{lo + 6:<4.0f} s  heading {np.median(heading[m]):4.0f}  tilt up to {tilt[m].max():4.1f} deg'
                  f'  error mean {np.round(true_err[m].mean(0), 3)}  worst {np.abs(true_err[m]).max():.3f}')


if __name__ == '__main__':
    main()
