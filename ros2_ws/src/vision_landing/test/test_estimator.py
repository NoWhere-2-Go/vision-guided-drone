import math

import numpy as np
import pytest

from vision_landing.estimator import MarkerEstimator


def test_first_measurement_is_taken_as_is():
    est = MarkerEstimator()
    assert est.estimate is None and est.age(0.0) == math.inf
    assert est.predict(0.0) == (None, None)
    assert est.update(1.0, [1, 2, 3])
    assert est.estimate == pytest.approx([1, 2, 3])
    assert est.velocity == pytest.approx([0, 0, 0])
    assert est.age(1.5) == pytest.approx(0.5)


def test_noise_is_reduced_and_a_still_marker_has_no_velocity():
    rng = np.random.default_rng(0)
    est = MarkerEstimator(measurement_noise=0.08)
    errors, speeds = [], []
    for i in range(300):
        est.update(i * 0.05, rng.normal(0, 0.08, 3))
        if i > 50:
            errors.append(np.linalg.norm(est.estimate))
            speeds.append(np.linalg.norm(est.velocity[:2]))
    assert np.mean(errors) < 0.06
    # nearly always below still_speed, so reported as exactly still
    assert np.mean(np.array(speeds) == 0.0) > 0.95


@pytest.mark.parametrize('speed', [0.5, 1.0, 2.0])
def test_learns_the_velocity_of_a_moving_marker(speed):
    rng = np.random.default_rng(1)
    est = MarkerEstimator()
    heading = math.radians(30)
    v = speed * np.array([math.cos(heading), math.sin(heading), 0.0])
    for i in range(80):  # 4 s at 20 Hz
        t = i * 0.05
        est.update(t, v * t + rng.normal(0, 0.05, 3))
    assert est.velocity == pytest.approx(v, abs=0.1)


def test_predicts_ahead_through_a_gap():
    est = MarkerEstimator()
    v = np.array([0.5, 0.0, 0.0])
    for i in range(80):
        est.update(i * 0.05, v * i * 0.05)
    position, velocity = est.predict(3.95 + 1.0)  # 1 s after the last sighting
    assert position == pytest.approx(v * 4.95, abs=0.05)
    assert velocity == pytest.approx(v, abs=0.02)
    # but not without limit
    far, _ = est.predict(3.95 + 100.0)
    assert far == pytest.approx(v * (3.95 + est.max_prediction), abs=0.05)


def test_follows_a_turning_marker():
    est = MarkerEstimator()
    rate, radius = 0.1, 5.0  # 0.5 m/s around a 5 m circle
    errors = []
    for i in range(400):
        t = i * 0.05
        p = radius * np.array([math.sin(rate * t), 1 - math.cos(rate * t), 0.0])
        est.update(t, p)
        if i > 60:
            errors.append(np.linalg.norm(est.estimate - p))
    assert max(errors) < 0.05


def test_single_wild_measurement_is_ignored():
    est = MarkerEstimator(gate=1.0)
    est.update(0.0, [0, 0, 0])
    assert not est.update(0.1, [5, 0, 0])
    assert est.estimate == pytest.approx([0, 0, 0])
    assert est.age(0.1) == pytest.approx(0.1)  # a rejected one doesn't count as seen


def test_gate_is_around_the_predicted_position():
    est = MarkerEstimator(gate=1.0)
    for i in range(60):
        est.update(i * 0.05, [1.0 * i * 0.05, 0, 0])  # 1 m/s
    # 2 s later it is 2 m further on: expected, so not an outlier
    assert est.update(2.95 + 2.0, [4.95, 0, 0])


def test_resets_when_the_marker_really_moved():
    est = MarkerEstimator(gate=1.0, reset_after=3)
    est.update(0.0, [0, 0, 0])
    for i in range(3):
        est.update(0.1 * (i + 1), [5, 0, 0])
    assert est.estimate == pytest.approx([5, 0, 0])
    assert est.velocity == pytest.approx([0, 0, 0])


def test_nan_measurements_are_ignored():
    est = MarkerEstimator()
    assert not est.update(0.0, [math.nan, 0, 0])
    assert est.estimate is None


def test_a_late_measurement_does_not_move_time_backwards():
    est = MarkerEstimator()
    est.update(1.0, [0, 0, 0])
    assert est.update(0.9, [0.01, 0, 0])
    assert est.last_update == 1.0
