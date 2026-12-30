"""Filters marker position measurements into a position and velocity. No ROS imports.

Positions are PX4 local NED metres. Times are seconds on the node's clock
(simulation time in the vision modes).
"""
import math

import numpy as np


class MarkerEstimator:
    """Constant-velocity Kalman filter for the marker, so a moving target can be followed.

    State: north, east, down position and velocity. Between sightings the marker is
    assumed to keep its velocity, with random accelerations of the size set by
    `accel_noise` (vertically `accel_noise_z`; a landing pad doesn't go up and down).
    `measurement_noise` is the standard deviation of one detection, in metres.

    A measurement more than `gate` metres from where the filter expects the marker is
    ignored, unless `reset_after` of them arrive in a row: then the marker really has
    jumped (or the first lock was wrong), so start again from the newest one.

    `predict(t)` gives the position and velocity at time t, extrapolated from the last
    accepted measurement by at most `max_prediction` seconds. That covers the image
    delay and short gaps in detection. A horizontal speed below `still_speed` is
    reported as zero: it is most likely noise, and extrapolating noise during the
    last, blind part of a landing would carry the drone off a marker that isn't moving.
    """

    def __init__(self, accel_noise=0.2, accel_noise_z=0.05, measurement_noise=0.08,
                 initial_speed=1.0, gate=1.0, reset_after=5, max_prediction=3.0,
                 still_speed=0.2):
        self.accel_noise = accel_noise
        self.accel_noise_z = accel_noise_z
        self.measurement_noise = measurement_noise
        self.initial_speed = initial_speed  # standard deviation of the unknown starting velocity
        self.gate = gate
        self.reset_after = reset_after
        self.max_prediction = max_prediction
        self.still_speed = still_speed
        self._x = None        # [n, e, d, vn, ve, vd] at self.last_update
        self._p = None        # its covariance
        self.last_update = -math.inf
        self.accepted = 0
        self._outliers = 0


    @property
    def estimate(self):
        """Position at the last accepted measurement, or None."""
        return None if self._x is None else self._x[:3].copy()

    @property
    def velocity(self):
        """Velocity (north, east, down) in m/s, or None. Horizontal speed below
        still_speed reads as zero; vertical velocity is always zero (a flat target)."""
        if self._x is None:
            return None
        v = self._x[3:].copy()
        if math.hypot(v[0], v[1]) < self.still_speed:
            v[:2] = 0.0
        v[2] = 0.0
        return v

    def predict(self, t):
        """(position, velocity) expected at time t, or (None, None) before the first sighting."""
        if self._x is None:
            return None, None
        dt = min(max(t - self.last_update, 0.0), self.max_prediction)
        v = self.velocity
        return self._x[:3] + v * dt, v

    def age(self, t):
        """Seconds since the last accepted measurement (inf if none yet)."""
        return t - self.last_update

    # writing
    
    def update(self, t, measurement):
        """Feed one measurement taken at time t. Returns True if it was used."""
        z = np.asarray(measurement, dtype=float)
        if not np.all(np.isfinite(z)):
            return False
        if self._x is None:
            return self._reset(t, z)
        # A late measurement (older than the last one) is used as if it were the last one.
        dt = max(t - self.last_update, 0.0)
        x, p = self._propagate(dt)
        if np.linalg.norm(z - x[:3]) > self.gate:
            self._outliers += 1
            if self._outliers >= self.reset_after:
                return self._reset(t, z)
            return False
        self._outliers = 0

        # Standard Kalman update with H = [I 0]: only position is measured.
        s = p[:3, :3] + np.eye(3) * self.measurement_noise ** 2
        gain = p[:, :3] @ np.linalg.inv(s)
        self._x = x + gain @ (z - x[:3])
        self._p = (np.eye(6) - gain @ np.hstack([np.eye(3), np.zeros((3, 3))])) @ p
        self.last_update = max(t, self.last_update)
        self.accepted += 1
        return True

    def _propagate(self, dt):
        f = np.eye(6)
        f[:3, 3:] = np.eye(3) * dt
        # White-noise acceleration: the usual discrete process noise per axis.
        q = np.zeros((6, 6))
        for axis, a in enumerate((self.accel_noise, self.accel_noise, self.accel_noise_z)):
            a2 = a * a
            q[axis, axis] = a2 * dt ** 3 / 3
            q[axis, axis + 3] = q[axis + 3, axis] = a2 * dt ** 2 / 2
            q[axis + 3, axis + 3] = a2 * dt
        return f @ self._x, f @ self._p @ f.T + q

    def _reset(self, t, z):
        self._x = np.concatenate([z, np.zeros(3)])
        self._p = np.diag([self.measurement_noise ** 2] * 3 + [self.initial_speed ** 2] * 3)
        self.last_update = t
        self.accepted += 1
        self._outliers = 0
        return True
