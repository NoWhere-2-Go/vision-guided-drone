"""Vision states against a fake drone that only sees the marker when it's in view."""
import math

import numpy as np
import pytest

from vision_landing.controller import MissionController, State, Telemetry
from vision_landing.estimator import MarkerEstimator

DT = 0.05
MARKER_DOWN = 0.23  # marker is this far below the body origin when sitting on it


class VisionDrone:
    def __init__(self, marker=(0.0, 0.0), noise=0.02, seed=0, marker_velocity=(0.0, 0.0),
                 turn_rate=0.0, delay=0.1, estimator=None):
        self.tel = Telemetry(position_valid=True)
        self.marker = np.array([marker[0], marker[1], MARKER_DOWN])
        self.marker_velocity = np.array(marker_velocity, dtype=float)  # north, east m/s
        self.turn_rate = turn_rate  # rad/s the marker's direction of travel turns
        self.moving = True          # set False to keep the marker still for now
        self.delay = delay          # detections describe the marker this long ago
        self._history = []          # (t, marker position)
        self.vz_settle = 0.0        # PX4's vertical speed estimate lags the truth by this (s)
        self.landed_at = None       # when it came back down to the ground
        self._airborne = False
        self.noise = noise
        self.rng = np.random.default_rng(seed)
        self.estimator = estimator or MarkerEstimator()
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
            if self.landed_at is None and self._airborne:
                self.landed_at = t
            if self.landing:
                t_.landed, t_.armed = True, False
        self._airborne = self._airborne or pos[2] < -0.5
        if self.stuck_at is not None and self.marker[2] - pos[2] < self.stuck_at:
            pos[2], self.vel[2] = self.marker[2] - self.stuck_at, 0.0
        reported_vz = t_.vz
        t_.x, t_.y, t_.z = pos
        t_.vx, t_.vy, t_.vz = self.vel
        if self.vz_settle > 0:
            t_.vz = reported_vz + (self.vel[2] - reported_vz) * min(1.0, DT / self.vz_settle)

        if self.moving:
            c, s = math.cos(self.turn_rate * DT), math.sin(self.turn_rate * DT)
            vn, ve = self.marker_velocity
            self.marker_velocity = np.array([c * vn - s * ve, s * vn + c * ve])
            self.marker[:2] += self.marker_velocity * DT

        # The camera sees the marker as it was `delay` ago, stamped with that time.
        self._history.append((t, self.marker.copy()))
        while self._history and self._history[0][0] < t - self.delay - 1e-9:
            self._history.pop(0)
        seen_t, seen = self._history[0]
        height = seen[2] - pos[2]
        offset = np.hypot(*(seen[:2] - pos[:2]))
        in_view = 0.6 < height < 8.0 and offset < 0.8 * height
        if in_view and not self.blind:
            self.estimator.update(seen_t, seen + self.rng.normal(0, self.noise, 3))
        position, velocity = self.estimator.predict(t)
        t_.marker = None if position is None else tuple(position)
        t_.marker_velocity = None if velocity is None else tuple(velocity)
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


def test_horizontal_speed_is_limited():  # relative to the marker; this one is still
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


# -- moving target ----------------------------------------------------------

def moving_target_landing(speed, heading_deg=0.0, turn_rate=0.0, seed=0, noise=0.03,
                          blind_at=None, blind_for=0.0, **kw):
    """Land on a marker that starts moving once the drone is searching above it."""
    h = math.radians(heading_deg)
    drone = VisionDrone(noise=noise, seed=seed, turn_rate=turn_rate,
                        marker_velocity=(speed * math.cos(h), speed * math.sin(h)))
    drone.moving = False
    controller = land_mode(goto_north=1.0, goto_east=0.5, **kw)
    errors = []
    blind_until = [None]

    def each(t, d, c, out):
        if c.state is State.SEARCH:
            d.moving = True
        if blind_at is not None and blind_until[0] is None and c.state is State.DESCEND \
                and d.marker[2] - d.tel.z < blind_at:
            blind_until[0] = t + blind_for
            d.blind = True
        if blind_until[0] is not None and t >= blind_until[0]:
            d.blind = False
        if c.state is State.DESCEND:
            errors.append(d.horizontal_error())
    # Touchdown: the fake has no pad to stand on, so measure where it touches the marker's height.
    states, _ = fly(controller, drone, each=each,
                    until=lambda d, c: c.state is State.FINAL and d.marker[2] - d.tel.z < 0.25)
    return drone, controller, states, errors


@pytest.mark.parametrize('heading', [0, 70, 160, 250])
def test_lands_on_a_target_moving_at_half_a_metre_a_second(heading):
    drone, controller, states, _ = moving_target_landing(0.5, heading, seed=heading)
    assert State.FINAL in states, controller.reason
    assert drone.horizontal_error() < 0.2


def test_lands_on_a_target_moving_at_one_metre_a_second():
    drone, controller, states, _ = moving_target_landing(1.0, 40)
    assert State.FINAL in states, controller.reason
    assert drone.horizontal_error() < 0.2


def test_lands_on_a_turning_target():
    # 0.5 m/s around a 5 m circle
    drone, controller, states, _ = moving_target_landing(0.5, 0, turn_rate=0.1)
    assert State.FINAL in states, controller.reason
    assert drone.horizontal_error() < 0.2


def test_feed_forward_keeps_it_centred_on_a_moving_target():
    _, _, _, with_ff = moving_target_landing(0.5, 30)
    _, _, _, without = moving_target_landing(0.5, 30, feed_forward=False)
    # Without it, the drone trails the marker by speed / gain (0.5 / 0.8 = 0.6 m), which is
    # outside the centring tolerance, so it can hardly descend at all.
    assert np.median(with_ff) < 0.1
    assert np.median(without) > 0.3


def test_carries_on_through_a_short_dropout_on_a_moving_target():
    drone, controller, states, _ = moving_target_landing(0.5, 120, blind_at=3.0, blind_for=0.8)
    assert State.FINAL in states, controller.reason
    assert drone.horizontal_error() < 0.2


def test_follows_the_prediction_while_lost():
    # A longer dropout: LOST keeps following where the marker should be, and picks it
    # up again in view instead of having to search for it.
    drone, controller, states, _ = moving_target_landing(0.5, 200, blind_at=3.0, blind_for=1.8)
    assert State.LOST in states and State.SEARCH not in order(states)[order(states).index(State.LOST):]
    assert drone.horizontal_error() < 0.2


# -- touchdown ---------------------------------------------------------------

def test_touchdown_is_declared_soon_after_reaching_the_ground():
    # Even when PX4's vertical speed estimate takes seconds to settle: touchdown is
    # judged from positions.
    drone = VisionDrone()
    drone.vz_settle = 3.0
    controller = land_mode()
    fly(controller, drone)
    assert controller.state is State.DONE, controller.reason
    done_at = drone.time  # fly stops once the controller has settled (disarm sent)
    assert drone.landed_at is not None
    assert done_at - drone.landed_at < controller.touchdown_seconds + 1.0


def test_touchdown_on_a_moving_target_is_declared_soon_after_contact():
    drone, controller, states, _ = moving_target_landing(0.5, 30)
    drone.vz_settle = 3.0
    fly(controller, drone)
    assert controller.state is State.DONE, controller.reason
    assert drone.time - drone.landed_at < controller.touchdown_seconds + 1.0


def test_final_descent_hands_over_to_px4_if_blind_for_too_long():
    drone = VisionDrone()
    # Held up in the air below where the camera loses the marker (0.6 m), but above
    # touchdown_height, so it can't count as down.
    drone.stuck_at = 0.55
    controller = land_mode(final_blind_limit=4.0, final_timeout=60.0)
    states, outputs = fly(controller, drone, seconds=120.0)
    assert State.FINAL in states
    assert controller.state in (State.LAND, State.DONE)
    assert 'unseen' in controller.reason
    assert not any('disarm' in o.commands for o in outputs)
