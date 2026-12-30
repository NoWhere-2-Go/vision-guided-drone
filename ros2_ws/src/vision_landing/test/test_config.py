"""config/landing.yaml must name exactly the settings landing_node declares."""
import inspect
import os

import yaml

from vision_landing.controller import MissionController
from vision_landing.estimator import MarkerEstimator

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'landing.yaml')


def arguments(cls, skip=()):
    return {name: arg.default for name, arg in inspect.signature(cls.__init__).parameters.items()
            if name != 'self' and name not in skip}


def landing_params():
    return yaml.safe_load(open(CONFIG))['landing_node']['ros__parameters']


def test_every_controller_setting_is_in_the_file_and_nothing_else():
    params = landing_params()
    names = set(params) - {'use_sim_time', 'filter', 'goto_yaw_deg'}
    assert names == set(arguments(MissionController, skip=('goto_yaw',)))


def test_every_filter_setting_is_in_the_file_and_nothing_else():
    assert set(landing_params()['filter']) == set(arguments(MarkerEstimator))


def test_tuning_values_match_the_code_defaults():
    # Mission values (where to fly, which mode) are examples; tuning should agree with
    # the code, so the file and the unit tests describe the same system.
    mission = {'mode', 'goto_north', 'goto_east', 'goto_yaw_deg', 'hover_seconds',
               'use_sim_time', 'filter'}
    params = landing_params()
    defaults = arguments(MissionController)
    for name, value in params.items():
        if name not in mission:
            assert value == defaults[name], name
    for name, value in params['filter'].items():
        assert value == arguments(MarkerEstimator)[name], name
