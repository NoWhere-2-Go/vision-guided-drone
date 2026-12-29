"""Filters marker position measurements. No ROS imports.

Positions are PX4 local NED metres. Times are seconds on PX4's clock.
"""
import math

import numpy as np


class MarkerEstimator:
    """Smooths the marker's NED position and rejects single bad detections.

    A measurement more than `gate` metres from the current estimate is ignored,
    unless `reset_after` of them arrive in a row: then the marker really has moved
    (or the first lock was wrong), so start again from the newest one.
    """

    def __init__(self, smoothing=0.4, gate=1.0, reset_after=5):
        self.smoothing = smoothing  # weight of each new measurement, 0..1
        self.gate = gate
        self.reset_after = reset_after
        self.estimate = None
        self.last_update = -math.inf
        self.accepted = 0
        self._outliers = 0

    def update(self, t, measurement):
        """Feed one measurement. Returns True if it was used."""
        p = np.asarray(measurement, dtype=float)
        if not np.all(np.isfinite(p)):
            return False
        if self.estimate is None:
            return self._reset(t, p)
        if np.linalg.norm(p - self.estimate) > self.gate:
            self._outliers += 1
            if self._outliers >= self.reset_after:
                return self._reset(t, p)
            return False
        self._outliers = 0
        self.estimate = self.estimate + self.smoothing * (p - self.estimate)
        self.last_update = t
        self.accepted += 1
        return True

    def age(self, t):
        """Seconds since the last accepted measurement (inf if none yet)."""
        return t - self.last_update

    def _reset(self, t, p):
        self.estimate = p
        self.last_update = t
        self.accepted += 1
        self._outliers = 0
        return True
