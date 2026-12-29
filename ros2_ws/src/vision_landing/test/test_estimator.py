import math

import numpy as np
import pytest

from vision_landing.estimator import MarkerEstimator


def test_first_measurement_is_taken_as_is():
    est = MarkerEstimator()
    assert est.estimate is None and est.age(0.0) == math.inf
    assert est.update(1.0, [1, 2, 3])
    assert est.estimate == pytest.approx([1, 2, 3])
    assert est.age(1.5) == pytest.approx(0.5)


def test_smooths_towards_new_measurements():
    est = MarkerEstimator(smoothing=0.5)
    est.update(0.0, [0, 0, 0])
    est.update(0.1, [0.4, 0, 0])
    assert est.estimate == pytest.approx([0.2, 0, 0])


def test_noise_is_reduced():
    rng = np.random.default_rng(0)
    est = MarkerEstimator(smoothing=0.3)
    errors = []
    for i in range(300):
        est.update(i * 0.05, rng.normal(0, 0.05, 3))
        if i > 50:
            errors.append(np.linalg.norm(est.estimate))
    assert np.mean(errors) < 0.05


def test_single_wild_measurement_is_ignored():
    est = MarkerEstimator(gate=1.0)
    est.update(0.0, [0, 0, 0])
    assert not est.update(0.1, [5, 0, 0])
    assert est.estimate == pytest.approx([0, 0, 0])
    assert est.age(0.1) == pytest.approx(0.1)  # a rejected one doesn't count as seen


def test_resets_when_the_marker_really_moved():
    est = MarkerEstimator(gate=1.0, reset_after=3)
    est.update(0.0, [0, 0, 0])
    for i in range(3):
        est.update(0.1 * (i + 1), [5, 0, 0])
    assert est.estimate == pytest.approx([5, 0, 0])


def test_nan_measurements_are_ignored():
    est = MarkerEstimator()
    assert not est.update(0.0, [math.nan, 0, 0])
    assert est.estimate is None
