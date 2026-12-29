"""Render a marker with a known pose, then check the detector recovers it."""
import cv2
import numpy as np
import pytest

from vision_landing.detector import MarkerDetector

K = np.array([[270.0, 0, 320.0], [0, 270.0, 240.0], [0, 0, 1.0]])
SIZE = 0.5


def render(tvec, rvec=(0.0, 0.0, 0.0), marker_id=0, noise=0.0):
    """Grey 640x480 image of a marker at tvec (camera frame), facing the camera, tilted by rvec."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    cells = 6  # 4x4 data bits plus a one-cell border
    px = cells * 20
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker = cv2.aruco.generateImageMarker(dictionary, marker_id, px)
    else:
        marker = cv2.aruco.drawMarker(dictionary, marker_id, px)
    half = SIZE / 2
    world = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]])
    # The marker frame has z out of the marker, towards the viewer, so a marker facing
    # the camera is turned half a turn about x. rvec is a further tilt on top of that.
    facing = cv2.Rodrigues(np.array([np.pi, 0.0, 0.0]))[0]
    tilt = cv2.Rodrigues(np.array(rvec, float))[0]
    pose = cv2.Rodrigues(tilt @ facing)[0]
    pixels, _ = cv2.projectPoints(world, pose, np.array(tvec, float), K, np.zeros(5))
    src = np.array([[0, 0], [px, 0], [px, px], [0, px]], dtype=np.float32)
    warp = cv2.getPerspectiveTransform(src, pixels.reshape(4, 2).astype(np.float32))
    image = cv2.warpPerspective(marker, warp, (640, 480), flags=cv2.INTER_AREA,
                                borderMode=cv2.BORDER_CONSTANT, borderValue=200)
    if noise:
        image = np.clip(image + np.random.default_rng(0).normal(0, noise, image.shape), 0, 255)
    return image.astype(np.uint8)


@pytest.mark.parametrize('tvec', [(0, 0, 2.0), (0.3, -0.2, 3.0), (-0.5, 0.4, 4.0), (0, 0, 5.0)])
def test_recovers_position_of_a_straight_on_marker(tvec):
    detection = MarkerDetector(SIZE).detect(render(tvec), K)
    assert detection is not None
    assert detection.marker_id == 0
    assert detection.tvec[:2] == pytest.approx(tvec[:2], abs=0.05)
    # Range is the weak axis: one pixel of corner error is ~3% of range when the
    # marker is only ~30 px wide.
    assert detection.tvec[2] == pytest.approx(tvec[2], rel=0.03)


def test_recovers_position_of_a_tilted_marker():
    tvec = (0.2, 0.1, 3.0)
    detection = MarkerDetector(SIZE).detect(render(tvec, rvec=(0.2, -0.15, 0.4)), K)
    assert detection is not None
    assert detection.tvec == pytest.approx(tvec, abs=0.08)


def test_survives_image_noise():
    detection = MarkerDetector(SIZE).detect(render((0, 0, 3.0), noise=8.0), K)
    assert detection is not None
    assert detection.tvec == pytest.approx((0, 0, 3.0), abs=0.1)


def test_ignores_a_different_marker_id():
    assert MarkerDetector(SIZE, marker_id=0).detect(render((0, 0, 3.0), marker_id=7), K) is None


def test_blank_image_gives_nothing():
    assert MarkerDetector(SIZE).detect(np.full((480, 640), 200, np.uint8), K) is None


@pytest.mark.parametrize('marker_id', range(1, 50))
def test_other_markers_are_never_mistaken_for_ours_even_when_small(marker_id):
    # 8 m away the marker is ~17 px wide and the detector is tolerant of bad bits.
    assert MarkerDetector(SIZE, marker_id=0).detect(render((0.2, -0.1, 8.0), marker_id=marker_id), K) is None


def test_random_noise_is_not_a_marker():
    rng = np.random.default_rng(1)
    for _ in range(20):
        noise = rng.integers(0, 256, (480, 640), dtype=np.uint8)
        assert MarkerDetector(SIZE).detect(noise, K) is None


def test_small_marker_at_8_m_is_found():
    detection = MarkerDetector(SIZE).detect(render((0.3, -0.2, 8.0)), K)
    assert detection is not None
    assert detection.tvec[:2] == pytest.approx((0.3, -0.2), abs=0.1)
