"""ArUco marker detection and pose estimation. No ROS imports.

Poses are in OpenCV's camera frame: x right, y down, z forward (along the optical axis).
"""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class Detection:
    marker_id: int
    corners: np.ndarray  # (4, 2) pixels: top-left, top-right, bottom-right, bottom-left
    rvec: np.ndarray     # (3,) Rodrigues rotation, marker frame -> camera frame
    tvec: np.ndarray     # (3,) marker centre in the camera frame, metres
    reprojection_error: float  # mean pixel error of the fitted pose


def _make_parameters():
    if hasattr(cv2.aruco, 'DetectorParameters_create'):  # OpenCV <= 4.6
        params = cv2.aruco.DetectorParameters_create()
    else:
        params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # Tuned on real simulator frames so the 0.5 m marker is found from 8 m, where it is
    # only ~17 px wide (default settings found it in 10% of frames, these in ~87%):
    params.minMarkerPerimeterRate = 0.01     # allow very small markers
    params.adaptiveThreshWinSizeStep = 4     # try more threshold window sizes
    params.perspectiveRemovePixelPerCell = 8  # sample each cell more finely
    params.errorCorrectionRate = 1.0         # tolerate more wrong bits (we only accept our own id)
    return params


class MarkerDetector:
    def __init__(self, marker_size, marker_id=0, dictionary='DICT_4X4_50',
                 max_reprojection_error=3.0):
        self.marker_size = marker_size  # side length of the black border, metres
        self.marker_id = marker_id
        self.max_reprojection_error = max_reprojection_error
        self._dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary))
        self._params = _make_parameters()
        self._detector = (cv2.aruco.ArucoDetector(self._dictionary, self._params)
                          if hasattr(cv2.aruco, 'ArucoDetector') else None)
        half = marker_size / 2.0
        # Same corner order as the detector reports.
        self._object_points = np.array([[-half, half, 0], [half, half, 0],
                                        [half, -half, 0], [-half, -half, 0]], dtype=np.float64)

    def detect(self, gray, camera_matrix, distortion=None):
        """Find the wanted marker in a greyscale image. Returns a Detection or None."""
        if self._detector is not None:
            corners, ids, _ = self._detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(gray, self._dictionary, parameters=self._params)
        if ids is None:
            return None
        for quad, marker_id in zip(corners, ids.ravel()):
            if int(marker_id) == self.marker_id:
                return self._estimate_pose(quad.reshape(4, 2), camera_matrix, distortion)
        return None

    def _estimate_pose(self, corners, camera_matrix, distortion):
        dist = np.zeros(5) if distortion is None else np.asarray(distortion, dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(self._object_points, corners.astype(np.float64),
                                      camera_matrix, dist, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or tvec[2, 0] <= 0:
            return None
        projected, _ = cv2.projectPoints(self._object_points, rvec, tvec, camera_matrix, dist)
        error = float(np.mean(np.linalg.norm(projected.reshape(4, 2) - corners, axis=1)))
        if error > self.max_reprojection_error:
            return None
        return Detection(int(self.marker_id), corners, rvec.reshape(3), tvec.reshape(3), error)

    def draw(self, image, detection, camera_matrix, distortion=None):
        """Draw the outline, axes and range onto a BGR image (in place)."""
        dist = np.zeros(5) if distortion is None else distortion
        cv2.polylines(image, [detection.corners.astype(np.int32).reshape(-1, 1, 2)],
                      True, (0, 255, 0), 2)
        cv2.drawFrameAxes(image, camera_matrix, dist, detection.rvec, detection.tvec,
                          self.marker_size / 2.0)
        return image
