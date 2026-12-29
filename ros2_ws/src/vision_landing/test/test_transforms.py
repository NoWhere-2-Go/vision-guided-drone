"""Hand-worked frame cases. Run: python3 -m pytest test"""
import numpy as np
import pytest

from vision_landing.transforms import (CAMERA_OFFSET_BODY, camera_to_ned, ned_to_camera,
                                       quat_to_rotation, rotation_to_quat)

NO_OFFSET = np.zeros(3)
ORIGIN = np.zeros(3)


def quat_from_euler(roll=0.0, pitch=0.0, yaw=0.0):
    """PX4 attitude quaternion (w, x, y, z), body FRD -> NED, from yaw-pitch-roll."""
    cr, sr = np.cos(roll / 2), np.sin(roll / 2)
    cp, sp = np.cos(pitch / 2), np.sin(pitch / 2)
    cy, sy = np.cos(yaw / 2), np.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


LEVEL = quat_from_euler()
HEADING_EAST = quat_from_euler(yaw=np.pi / 2)


def to_ned(p_camera, q=LEVEL, drone=ORIGIN):
    return camera_to_ned(p_camera, q, drone, camera_offset=NO_OFFSET)


def test_marker_straight_below_is_straight_below_in_ned():
    assert to_ned([0, 0, 5]) == pytest.approx([0, 0, 5])


def test_image_right_is_east_when_heading_north():
    assert to_ned([1, 0, 5]) == pytest.approx([0, 1, 5])


def test_image_up_is_north_when_heading_north():
    # y is image-down in OpenCV, so image-up is negative y.
    assert to_ned([0, -1, 5]) == pytest.approx([1, 0, 5])


def test_image_down_is_south_when_heading_north():
    assert to_ned([0, 1, 5]) == pytest.approx([-1, 0, 5])


def test_heading_east_turns_image_up_into_east():
    assert to_ned([0, -1, 5], HEADING_EAST) == pytest.approx([0, 1, 5])


def test_heading_east_turns_image_right_into_south():
    assert to_ned([1, 0, 5], HEADING_EAST) == pytest.approx([-1, 0, 5])


def test_position_is_added():
    assert to_ned([0, 0, 5], drone=[10, 20, -3]) == pytest.approx([10, 20, 2])


def test_camera_offset_moves_the_estimate_by_the_mount_height():
    # The camera is below the body origin, so the marker is further below the body.
    got = camera_to_ned([0, 0, 5], LEVEL, ORIGIN)
    assert got == pytest.approx([0, 0, 5 + CAMERA_OFFSET_BODY[2]])


def test_roll_right_makes_a_marker_below_appear_right_in_the_image():
    # Banking right (right wing down) turns the belly, and so the camera, towards the
    # left. A marker that is truly straight below is then to the right of the view.
    q = quat_from_euler(roll=np.radians(10))
    p_camera = ned_to_camera([0, 0, 5], q, ORIGIN, camera_offset=NO_OFFSET)
    assert p_camera[0] > 0 and abs(p_camera[1]) < 1e-9


def test_nose_up_makes_a_marker_below_appear_toward_image_down():
    # Nose up turns the belly forward, so the marker straight below is behind the
    # view: towards the bottom of the image (positive y).
    q = quat_from_euler(pitch=np.radians(10))
    p_camera = ned_to_camera([0, 0, 5], q, ORIGIN, camera_offset=NO_OFFSET)
    assert p_camera[1] > 0 and abs(p_camera[0]) < 1e-9


@pytest.mark.parametrize('seed', range(20))
def test_round_trip_for_random_attitudes_and_positions(seed):
    rng = np.random.default_rng(seed)
    q = quat_from_euler(*rng.uniform(-0.6, 0.6, 2), rng.uniform(-np.pi, np.pi))
    drone = rng.uniform(-10, 10, 3)
    marker = rng.uniform(-10, 10, 3)
    assert camera_to_ned(ned_to_camera(marker, q, drone), q, drone) == pytest.approx(marker)


def test_a_fixed_marker_stays_put_as_the_drone_moves_yaws_and_tilts():
    marker = np.array([2.0, -1.0, 0.25])
    for roll, pitch, yaw, drone in [(0, 0, 0, [0, 0, -4]),
                                    (0.1, -0.05, 0.0, [1, 0, -4]),
                                    (-0.08, 0.12, 1.2, [3, 2, -5]),
                                    (0.0, 0.0, -2.0, [-1, 1, -3])]:
        q = quat_from_euler(roll, pitch, yaw)
        seen = ned_to_camera(marker, q, np.array(drone, dtype=float))
        assert camera_to_ned(seen, q, np.array(drone, dtype=float)) == pytest.approx(marker)


def test_quaternion_rotation_round_trip():
    for seed in range(20):
        rng = np.random.default_rng(seed)
        q = quat_from_euler(*rng.uniform(-1, 1, 2), rng.uniform(-3, 3))
        assert rotation_to_quat(quat_to_rotation(q)) == pytest.approx(q, abs=1e-9)


def test_rotation_matrices_are_proper():
    r = quat_to_rotation(quat_from_euler(0.3, -0.2, 1.0))
    assert r @ r.T == pytest.approx(np.eye(3))
    assert np.linalg.det(r) == pytest.approx(1.0)
