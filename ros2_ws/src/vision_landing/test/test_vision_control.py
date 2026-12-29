"""Vision states against a fake drone that only sees the marker when it's in view."""
import math

import numpy as np
import pytest

from vision_landing.controller import MissionController, State, Telemetry
from vision_landing.estimator import MarkerEstimator

DT = 0.05
MARKER_DOWN = 0.23  # marker is this far below the body origin when sitting on it


class VisionDrone:
    def __init__(self, marker=(0.0, 0.0), noise=0.02, seed=0):
        self.tel = Telemetry(position_valid=True)
        self.marker = np.array([marker[0], marker[1], MARKER_DOWN])
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        self.estimator = MarkerEstimator()
        self.blind = False          # camera sees nothing
        self.stuck_at = None        # can't descend below this height above the marker
        self.landing = False
        self.cmd = None             # last Output with a setpoint
        self.vel = np.zeros(3)
        self.time = 0.0             # carries on across fly() calls

    def apply(self, out):
        if out.setpoint:
            self.cmd = out
        for command in out.commands:
            if command == 'offboard':
                self.tel.offboard = True
            elif command == 'arm':
                self.tel.armed = True
            elif command == 'land':
                self.tel.offboard, self.landing = False, True
            elif command == 'disarm':
                self.tel.armed = False

    def step(self, t):
        t_ = self.tel
        pos = np.array([t_.x, t_.y, t_.z])
        want = np.zeros(3)
        if self.landing and t_.armed:
            want = np.array([0, 0, 0.7])
        elif self.cmd and t_.armed and t_.offboard:
            sp = np.array(self.cmd.setpoint[:3], dtype=float)
            if np.all(np.isfinite(sp)):
                want = np.clip(1.5 * (sp - pos), -2.0, 2.0)
            else:
                want = np.array(self.cmd.velocity, dtype=float)
        self.vel += (want - self.vel) * min(1.0, DT / 0.3)  # PX4 doesn't respond instantly
        pos = pos + self.vel * DT
        if pos[2] >= 0.0:  # ground
            pos[2], self.vel[2] = 0.0, 0.0
            if self.landing:
                t_.landed, t_.armed = True, False
        if self.stuck_at is not None and self.marker[2] - pos[2] < self.stuck_at:
            pos[2], self.vel[2] = self.marker[2] - self.stuck_at, 0.0
        t_.x, t_.y, t_.z = pos
        t_.vx, t_.vy, t_.vz = self.vel

        height = self.marker[2] - pos[2]
        offset = np.hypot(*(self.marker[:2] - pos[:2]))
        in_view = 0.6 < height < 8.0 and offset < 0.8 * height
        if in_view and not self.blind:
            self.estimator.update(t, self.marker + self.rng.normal(0, self.noise, 3))
        t_.marker = None if self.estimator.estimate is None else tuple(self.estimator.estimate)
        t_.marker_age = self.estimator.age(t)

    def horizontal_error(self):
        return float(np.hypot(self.tel.x - self.marker[0], self.tel.y - self.marker[1]))


def fly(controller, drone, seconds=300.0, until=None, each=None):
    t, end, states, outputs = drone.time, drone.time + seconds, [], []
    while t < end and not controller.settled:
        out = controller.step(t, drone.tel)
        if each:  # before the drone moves, so it sees what the controller saw
            each(t, drone, controller, out)
        drone.apply(out)
        drone.step(t)
        states.append(controller.state)
        outputs.append(out)
        t += DT
        drone.time = t
        if until and until(drone, controller):
            break
    return states, outputs


def order(states):
    return [s for i, s in enumerate(states) if i == 0 or states[i - 1] is not s]


def land_mode(**kw):
    kw.setdefault('takeoff_altitude', 5.0)
    kw.setdefault('goto_north', 3.0)
    kw.setdefault('goto_east', 0.0)
    return MissionController(mode='land', **kw)


def test_lands_on_the_marker_from_3_m_away():
    drone = VisionDrone()
    controller = land_mode()
    states, outputs = fly(controller, drone)
    assert controller.state is State.DONE, controller.reason
    assert order(states)[-6:] == [State.GOTO, State.SEARCH, State.APPROACH, State.DESCEND,
                                  State.FINAL, State.DONE]
    assert drone.horizontal_error() < 0.2
    assert not drone.tel.armed  # disarmed at touchdown


@pytest.mark.parametrize('seed', range(5))
def test_lands_from_various_offsets_with_noisy_detections(seed):
    rng = np.random.default_rng(seed)
    north, east = rng.uniform(-3, 3, 2)
    drone = VisionDrone(noise=0.05, seed=seed)
    controller = land_mode(goto_north=north, goto_east=east)
    fly(controller, drone)
    assert controller.state is State.DONE, controller.reason
    assert drone.horizontal_error() < 0.2


def test_horizontal_speed_is_limited():
    drone = VisionDrone()
    controller = land_mode(max_speed_xy=1.0)
    _, outputs = fly(controller, drone)
    speeds = [math.hypot(o.velocity[0], o.velocity[1]) for o in outputs if o.velocity]
    assert speeds and max(speeds) <= 1.0 + 1e-9


def test_track_mode_holds_over_the_marker_then_lands_in_place():
    drone = VisionDrone(noise=0.05)
    controller = MissionController(mode='track', takeoff_altitude=5.0, goto_north=3.0,
                                   track_seconds=30.0)
    errors = []

    def record(t, d, c, out):
        if c.state is State.TRACK:
            errors.append(d.horizontal_error())

    states, _ = fly(controller, drone, each=record)
    assert State.TRACK in states and State.DESCEND not in states
    assert len(errors) * DT == pytest.approx(30.0, abs=0.2)
    assert max(errors) < 0.2
    assert State.LAND in states  # PX4's land mode afterwards


def test_descends_only_while_centred():
    drone = VisionDrone(noise=0.0)
    controller = land_mode()
    fly(controller, drone, until=lambda d, c: c.state is State.DESCEND and -d.tel.z < 3.0)
    drone.marker[:2] += [0.7, 0.0]  # the marker appears to jump sideways
    seen = []

    def record(t, d, c, out):
        # What the controller believes (it can only act on its filtered estimate).
        if c.state is State.DESCEND and out.velocity:
            dn, de, height = c._marker_offset(d.tel)
            seen.append((math.hypot(dn, de), c._center_tolerance(height), out.velocity[2]))

    controller_state_before = controller.state
    fly(controller, drone, seconds=8.0, each=record)
    off_centre = [vz for err, tol, vz in seen if err >= tol]
    assert controller_state_before is State.DESCEND
    assert off_centre and all(vz == 0.0 for vz in off_centre)
    assert any(vz > 0 for err, tol, vz in seen if err < tol)  # and resumes once centred
    assert controller.state in (State.DESCEND, State.FINAL, State.DONE)


def test_short_loss_holds_then_carries_on_descending():
    drone = VisionDrone()
    controller = land_mode()
    fly(controller, drone, until=lambda d, c: c.state is State.DESCEND and -d.tel.z < 3.5)
    drone.blind = True
    states, _ = fly(controller, drone, seconds=1.2)
    assert State.LOST in states
    drone.blind = False
    states, _ = fly(controller, drone)
    assert order(states)[:2] == [State.LOST, State.DESCEND]
    assert controller.state is State.DONE
    assert drone.horizontal_error() < 0.2


def test_long_loss_climbs_back_and_searches_again():
    drone = VisionDrone()
    controller = land_mode(lost_hold=2.0)
    fly(controller, drone, until=lambda d, c: c.state is State.DESCEND and -d.tel.z < 2.5)
    drone.blind = True
    states, _ = fly(controller, drone, seconds=8.0)
    assert order(states) == [State.DESCEND, State.LOST, State.SEARCH]
    assert -drone.tel.z == pytest.approx(5.0, abs=0.3)  # back at the search altitude
    drone.blind = False
    fly(controller, drone)
    assert controller.state is State.DONE
    assert drone.horizontal_error() < 0.2


def test_marker_never_seen_climbs_then_lands_in_place():
    drone = VisionDrone()
    drone.blind = True
    controller = land_mode(search_timeout=5.0, search_climb=2.0, max_search_altitude=9.0)
    heights = []
    fly(controller, drone, each=lambda t, d, c, o: heights.append(-d.tel.z))
    assert 'marker not found' in controller.reason
    assert max(heights) == pytest.approx(9.0, abs=0.3)  # 5 -> 7 -> 9 m


def test_stalling_in_the_air_is_not_taken_for_touchdown():
    drone = VisionDrone()
    drone.stuck_at = 0.7  # something stops it 0.7 m above the marker
    controller = land_mode(final_timeout=10.0)
    states, outputs = fly(controller, drone)
    assert State.FINAL in states
    assert controller.state is not State.DONE or 'timed out' in controller.reason
    assert not any('disarm' in o.commands for o in outputs)


def test_track_time_carries_on_through_a_short_loss():
    drone = VisionDrone(noise=0.02)
    controller = MissionController(mode='track', takeoff_altitude=5.0, goto_north=3.0,
                                   track_seconds=20.0)
    fly(controller, drone, until=lambda d, c: c.state is State.TRACK)
    start = drone.time
    fly(controller, drone, seconds=10.0)
    drone.blind = True
    states, _ = fly(controller, drone, seconds=1.5)
    assert State.LOST in states
    drone.blind = False
    fly(controller, drone, until=lambda d, c: c.state is State.LAND)
    assert drone.time - start == pytest.approx(20.0, abs=0.5)  # not restarted by the loss


def test_track_mode_waits_until_within_20_cm():
    drone = VisionDrone(noise=0.0)
    controller = MissionController(mode='track', takeoff_altitude=5.0, goto_north=3.0)
    fly(controller, drone, until=lambda d, c: c.state is State.TRACK)
    assert drone.horizontal_error() < 0.2
