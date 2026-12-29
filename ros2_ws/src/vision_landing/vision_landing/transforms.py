"""Frame conversions: camera -> drone body -> local NED. No ROS imports.

Frames (all right-handed):
  camera  OpenCV optical: x right in the image, y down in the image, z along the view.
  body    PX4 FRD: x forward, y right, z down.
  NED     PX4 local frame: x north, y east, z down, origin where PX4 started.

The camera on this drone looks straight down with the top of the image towards the
nose. So image-right is body-right, image-up is body-forward, view is body-down.
"""
import numpy as np

# Columns are the camera axes written in body axes.
R_BODY_CAMERA = np.array([[0.0, -1.0, 0.0],
                          [1.0, 0.0, 0.0],
                          [0.0, 0.0, 1.0]])

# Camera position in the body frame (FRD), metres. From the Gazebo model: the camera
# sits 14 cm below the body origin (base_link z=0.24, camera z=0.10 in the model).
CAMERA_OFFSET_BODY = np.array([0.0, 0.0, 0.14])


def quat_to_rotation(q):
    """Rotation matrix for a unit quaternion (w, x, y, z). PX4's attitude q maps body -> NED."""
    w, x, y, z = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def rotation_to_quat(r):
    """Unit quaternion (w, x, y, z) for a rotation matrix."""
    trace = np.trace(r)
    if trace > 0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = [0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k])
        q = [0.0] * 4
        q[0] = (r[k, j] - r[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (r[j, i] + r[i, j]) / s
        q[1 + k] = (r[k, i] + r[i, k]) / s
    q = np.array(q)
    return q if q[0] >= 0 else -q


def camera_to_ned(p_camera, q_body_to_ned, drone_ned,
                  r_body_camera=R_BODY_CAMERA, camera_offset=CAMERA_OFFSET_BODY):
    """A point seen in the camera frame -> local NED."""
    p_body = r_body_camera @ np.asarray(p_camera, dtype=float) + camera_offset
    return np.asarray(drone_ned, dtype=float) + quat_to_rotation(q_body_to_ned) @ p_body


def ned_to_camera(p_ned, q_body_to_ned, drone_ned,
                  r_body_camera=R_BODY_CAMERA, camera_offset=CAMERA_OFFSET_BODY):
    """Inverse of camera_to_ned: where a NED point appears in the camera frame."""
    p_body = quat_to_rotation(q_body_to_ned).T @ (np.asarray(p_ned, dtype=float)
                                                  - np.asarray(drone_ned, dtype=float))
    return r_body_camera.T @ (p_body - camera_offset)
