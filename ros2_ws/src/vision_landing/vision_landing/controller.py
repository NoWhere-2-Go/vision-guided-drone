"""Mission state machine. No ROS imports, so it can be unit tested anywhere.

Positions are PX4 local NED metres: x north, y east, z down (altitude is -z).

Modes:
  waypoint  take off, fly to the goto point, land there with PX4's land mode.
  track     take off, fly to the goto point, find the marker, hold above it for
            track_seconds, then land in place with PX4's land mode.
  land      take off, fly to the goto point, find the marker and land on it.

Vision states steer by velocity towards the filtered marker position minus the
drone's current position. Both are in PX4's frame, so PX4's slow position drift
cancels, and a small heading error only bends the path a little. The marker's own
estimated velocity is added on top (feed-forward), so a moving target is followed
without lagging behind it.
"""
import math
from dataclasses import dataclass, field
from enum import Enum

NAN = math.nan


class State(Enum):
    WAIT_POSITION = 'wait_position'
    ENGAGE = 'engage'
    TAKEOFF = 'takeoff'
    GOTO = 'goto'
    SEARCH = 'search'      # hold and wait to see the marker
    APPROACH = 'approach'  # centre over it at the search altitude
    TRACK = 'track'        # stay centred over it (track mode)
    DESCEND = 'descend'    # come down while centred
    FINAL = 'final'        # too close to see it: straight down to touchdown
    LOST = 'lost'          # marker lost: hold, then go back up and search
    LAND = 'land'          # PX4's own land mode
    DONE = 'done'
    FAILED = 'failed'


VISION_STATES = (State.SEARCH, State.APPROACH, State.TRACK, State.DESCEND,
                 State.FINAL, State.LOST)


@dataclass
class Telemetry:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    vz: float = 0.0
    heading: float = 0.0
    position_valid: bool = False
    armed: bool = False
    offboard: bool = False  # PX4 is currently in offboard mode
    landed: bool = False
    marker: tuple = None    # filtered marker position (north, east, down) now, or None
    marker_velocity: tuple = None  # its velocity (north, east, down) in m/s, or None
    marker_age: float = math.inf  # seconds since the marker was last seen


@dataclass
class Output:
    """What to send this cycle.

    setpoint is (x, y, z, yaw), or None to send nothing. A NaN position means
    "not controlled": then velocity (vx, vy, vz) is the command.
    """
    setpoint: tuple = None
    velocity: tuple = None
    commands: list = field(default_factory=list)  # 'offboard', 'arm', 'land', 'disarm'


def _clip_norm(vx, vy, limit):
    speed = math.hypot(vx, vy)
    if speed > limit:
        return vx * limit / speed, vy * limit / speed
    return vx, vy


def _clip(v, limit):
    return max(-limit, min(limit, v))


class MissionController:
    def __init__(self, takeoff_altitude=5.0, goto_north=5.0, goto_east=0.0,
                 tolerance=0.3, hold_seconds=2.0, engage_cycles=10,
                 command_period=1.0, engage_timeout=20.0, stage_timeout=60.0,
                 land_timeout=150.0, ground_tolerance=0.15, goto_yaw=0.0,
                 hover_seconds=None, mode='waypoint', track_seconds=30.0,
                 gain_xy=0.8, max_speed_xy=1.5, gain_z=0.8, max_speed_z=1.0,
                 descent_speed=0.6, final_speed=0.3, center_ratio=0.08,
                 center_min=0.10, center_max=0.40, center_hold=1.0,
                 commit_height=0.8, marker_fresh=1.0, lost_hold=2.0, lookahead=0.3,
                 track_tolerance=0.2, feed_forward=True, max_target_speed=3.0,
                 search_timeout=15.0, search_climb=2.0, max_search_altitude=9.0,
                 touchdown_speed=0.1, touchdown_seconds=1.0, touchdown_height=0.5,
                 final_timeout=30.0, final_blind_limit=4.0):
        if mode not in ('waypoint', 'track', 'land'):
            raise ValueError(f'unknown mode {mode!r}')
        self.mode = mode
        self.takeoff_altitude = takeoff_altitude
        self.goto_offset = (goto_north, goto_east)
        self.goto_yaw = goto_yaw  # radians, added to the starting heading at the goto point
        self.tolerance = tolerance
        self.hold_seconds = hold_seconds
        # How long to stay at the goto point before landing (default: hold_seconds).
        self.hover_seconds = hold_seconds if hover_seconds is None else hover_seconds
        self.engage_cycles = engage_cycles
        self.command_period = command_period
        self.engage_timeout = engage_timeout
        self.stage_timeout = stage_timeout
        # PX4 can take ~1 min to declare touchdown after reaching the ground in SITL.
        self.land_timeout = land_timeout
        # PX4's landed flag lags touchdown by minutes in SITL, so also accept
        # sitting within this height of the takeoff point for hold_seconds.
        self.ground_tolerance = ground_tolerance

        # Vision control
        self.track_seconds = track_seconds
        self.gain_xy = gain_xy            # m/s of horizontal speed per metre of offset
        self.max_speed_xy = max_speed_xy
        self.gain_z = gain_z              # same, vertically, for holding altitude
        self.max_speed_z = max_speed_z
        self.descent_speed = descent_speed
        self.final_speed = final_speed
        # Allowed horizontal offset to count as centred: center_ratio x height,
        # kept between center_min and center_max. Tighter as the drone gets lower.
        self.center_ratio = center_ratio
        self.center_min = center_min
        self.center_max = center_max
        self.center_hold = center_hold    # seconds centred before starting to descend
        # Below this height (body above the marker) the marker fills the camera's
        # view, so stop needing to see it and go straight down.
        self.commit_height = commit_height
        self.marker_fresh = marker_fresh  # a sighting older than this counts as lost
        # Steer by the offset expected this many seconds ahead at the current
        # velocity. Damps the overshoot that the drone's lag and image latency cause.
        self.lookahead = lookahead
        self.track_tolerance = track_tolerance  # track mode: centred means within this
        # Add the marker's estimated velocity to the command, at most max_target_speed.
        self.feed_forward = feed_forward
        self.max_target_speed = max_target_speed
        self.lost_hold = lost_hold        # wait this long for it to come back
        self.search_timeout = search_timeout
        self.search_climb = search_climb
        self.max_search_altitude = max_search_altitude
        # Touchdown: over the last touchdown_seconds, the height changed by less than
        # touchdown_speed x that time. Judged from positions rather than PX4's vertical
        # speed estimate, which can take seconds to settle once the drone is down.
        self.touchdown_speed = touchdown_speed
        self.touchdown_seconds = touchdown_seconds
        # On the ground the body is ~0.23 m above the marker, so below this counts as down.
        self.touchdown_height = touchdown_height
        self.final_timeout = final_timeout
        # Final descent without a sighting for this long, and not yet down: stop steering
        # to an old prediction and let PX4 land in place.
        self.final_blind_limit = final_blind_limit

        self.state = State.WAIT_POSITION
        self.reason = ''
        self._home = None
        self._yaw = 0.0
        self._cycles = 0
        self._stage_start = 0.0
        self._reached_since = None
        self._on_ground_since = None
        self._disarm_repeats = 0
        self._last_command = -math.inf
        self._search_altitude = takeoff_altitude
        self._search_xy = None
        self._seen_since = None
        self._centered_since = None
        self._heights = []             # (t, z) during the final descent
        self._hold = None              # (x, y, z) where the marker was lost
        self._lost_from = None         # state to return to when the marker comes back
        self._track_start = None       # when tracking began (kept through short losses)

    @property
    def finished(self):
        return self.state in (State.DONE, State.FAILED)

    @property
    def settled(self):
        """Finished, and nothing more left to send."""
        return self.finished and self._disarm_repeats == 0

    def step(self, t, tel):
        """Advance one cycle at time t (seconds). Returns what to send."""
        if self.finished:
            if self._disarm_repeats > 0:
                self._disarm_repeats -= 1
                return Output(commands=['disarm'])
            return Output()

        if self.state is State.WAIT_POSITION:
            if not tel.position_valid:
                return Output()
            self._home = (tel.x, tel.y, tel.z)
            self._yaw = tel.heading
            self._enter(State.ENGAGE, t)

        # Once engaged, losing offboard or disarming means someone or something
        # else took over (failsafe, operator). Stop sending rather than fight it.
        if self.state in (State.TAKEOFF, State.GOTO) + VISION_STATES:
            if not tel.armed:
                return self._fail('disarmed unexpectedly')
            if not tel.offboard:
                return self._fail('left offboard mode')

        if self.state is State.ENGAGE:
            return self._engage(t, tel)
        if self.state is State.TAKEOFF:
            return self._fly(t, tel, self._target(0.0, 0.0), State.GOTO, self.hold_seconds)
        if self.state is State.GOTO:
            next_state = State.LAND if self.mode == 'waypoint' else State.SEARCH
            return self._fly(t, tel, self._target(*self.goto_offset, yaw=self.goto_yaw),
                             next_state, self.hover_seconds)
        if self.state is State.SEARCH:
            return self._search(t, tel)
        if self.state in (State.APPROACH, State.TRACK, State.DESCEND):
            return self._servo_states(t, tel)
        if self.state is State.FINAL:
            return self._final(t, tel)
        if self.state is State.LOST:
            return self._lost(t, tel)
        return self._land(t, tel)

    # -- flight states ----------------------------------------------------

    def _engage(self, t, tel):
        # PX4 only accepts offboard after it has seen a setpoint stream, so
        # stream first, then switch mode and arm. Hold on the ground meanwhile.
        out = Output(setpoint=self._hold_on_ground())
        self._cycles += 1
        if tel.armed and tel.offboard:
            self._enter(State.TAKEOFF, t)
            return Output(setpoint=self._target(0.0, 0.0))
        if t - self._stage_start > self.engage_timeout:
            return self._fail('could not arm in offboard mode')
        if self._cycles >= self.engage_cycles and self._command_due(t):
            out.commands = ['offboard', 'arm']
        return out

    def _fly(self, t, tel, target, next_state, hold):
        out = Output(setpoint=target)
        distance = math.dist((tel.x, tel.y, tel.z), target[:3])
        if distance < self.tolerance:
            if self._reached_since is None:
                self._reached_since = t
            if t - self._reached_since >= hold:
                self._enter(next_state, t)
                if next_state is State.LAND:
                    self._last_command = t
                    out.commands = ['land']
                elif next_state is State.SEARCH:
                    self._search_xy = (target[0], target[1])
        else:
            self._reached_since = None
        if self.state is not next_state and t - self._stage_start > self.stage_timeout:
            return self._start_px4_land(t, out, f'{self.state.value} timed out, landing')
        return out

    def _land(self, t, tel):
        on_ground = (tel.z - self._home[2]) > -self.ground_tolerance
        if on_ground:
            if self._on_ground_since is None:
                self._on_ground_since = t
        else:
            self._on_ground_since = None
        touched_down = (self._on_ground_since is not None
                        and t - self._on_ground_since >= self.hold_seconds)
        if (tel.landed and not tel.armed) or touched_down:
            return self._done(t, tel)
        if t - self._stage_start > self.land_timeout:
            return self._fail('landing timed out')
        out = Output(setpoint=(tel.x, tel.y, tel.z, self._heading()))
        # Keep asking until PX4 has left offboard, so a dropped command can't strand us.
        if tel.offboard and self._command_due(t):
            out.commands = ['land']
        return out

    # -- vision states ----------------------------------------------------

    def _search(self, t, tel):
        sx, sy = self._search_xy
        out = Output(setpoint=(sx, sy, self._home[2] - self._search_altitude, self._heading()))
        if self._marker_visible(tel):
            if self._seen_since is None:
                self._seen_since = t
            if t - self._seen_since >= 0.5:  # a steady sighting, not a single frame
                self._enter(State.APPROACH, t)
            return out
        self._seen_since = None
        if t - self._stage_start > self.search_timeout:
            higher = self._search_altitude + self.search_climb
            if higher <= self.max_search_altitude:
                # Further up the camera sees more ground.
                self._search_altitude = higher
                self._enter(State.SEARCH, t)
            else:
                return self._start_px4_land(t, out, 'marker not found; landed in place')
        return out

    def _servo_states(self, t, tel):
        if not self._marker_visible(tel):
            return self._go_lost(t, tel)
        dn, de, height = self._marker_offset(tel)
        error = math.hypot(dn, de)
        tolerance = self.track_tolerance if self.mode == 'track' else self._center_tolerance(height)
        centred = self._update_centred(t, error < tolerance)
        dn, de = self._lead(dn, de, tel)

        if self.state is State.DESCEND:
            if height < self.commit_height:
                self._enter(State.FINAL, t)
                return self._final(t, tel)
            # Descend only while centred; otherwise stop and re-centre.
            vz = self._descent_rate(height) if error < self._center_tolerance(height) else 0.0
            return self._velocity(dn, de, vz, tel)

        out = self._velocity(dn, de, self._hold_altitude_vz(tel), tel)
        if self.state is State.APPROACH and centred:
            if self.mode == 'land':
                self._enter(State.DESCEND, t)
            else:
                self._enter(State.TRACK, t)
                self._track_start = t
        elif self.state is State.TRACK and t - self._track_start >= self.track_seconds:
            return self._start_px4_land(t, out, '')
        return out

    def _final(self, t, tel):
        # The marker is too close to see; steer to its last known position and go
        # straight down. Touchdown: still asking to descend, but no longer moving.
        if tel.marker is None:
            return self._start_px4_land(t, Output(setpoint=(tel.x, tel.y, tel.z, self._heading())),
                                        'no marker estimate for the final descent')
        dn, de, height = self._marker_offset(tel)
        dn, de = self._lead(dn, de, tel)
        # "Not moving" only means touchdown close to the marker's height: a drone that
        # stalls in the air must never be taken for landed (we disarm at touchdown).
        if (t - self._stage_start > 1.0 and height < self.touchdown_height
                and self._stopped_descending(t, tel)):
            return self._done(t, tel)
        hold = Output(setpoint=(tel.x, tel.y, tel.z, self._heading()))
        if t - self._stage_start > self.final_timeout:
            return self._start_px4_land(t, hold, 'final descent timed out')
        if tel.marker_age > self.final_blind_limit:
            return self._start_px4_land(t, hold, 'marker unseen too long in the final descent')
        return self._velocity(dn, de, self.final_speed, tel)

    def _stopped_descending(self, t, tel):
        heights = self._heights
        heights.append((t, tel.z))
        while len(heights) > 1 and heights[1][0] <= t - self.touchdown_seconds:
            heights.pop(0)
        span = t - heights[0][0]
        if span < self.touchdown_seconds - 1e-6:
            return False
        zs = [z for _, z in heights]
        return max(zs) - min(zs) < self.touchdown_speed * span

    def _lost(self, t, tel):
        # Keep following where the filter predicts the marker is (for a still marker,
        # where it was last seen), at the height it was lost at.
        vz = _clip(self.gain_z * (self._hold[2] - tel.z), self.max_speed_z)
        if tel.marker is not None:
            dn, de, _ = self._marker_offset(tel)
            out = self._velocity(*self._lead(dn, de, tel), vz, tel)
        else:
            out = Output(setpoint=(*self._hold, self._heading()))
        if self._marker_visible(tel):
            self._enter(self._lost_from, t)
            return out
        if t - self._stage_start >= self.lost_hold:
            # Go back up to the search altitude above where we are and look again.
            self._search_xy = (tel.x, tel.y)
            self._enter(State.SEARCH, t)
        return out

    # -- helpers --------------------------------------------------------

    def _marker_visible(self, tel):
        return tel.marker is not None and tel.marker_age < self.marker_fresh

    def _marker_offset(self, tel):
        """Horizontal offset to the marker (north, east) and height above it, metres."""
        mn, me, md = tel.marker
        return mn - tel.x, me - tel.y, md - tel.z

    def _target_velocity(self, tel):
        if not self.feed_forward or tel.marker_velocity is None:
            return 0.0, 0.0
        return _clip_norm(tel.marker_velocity[0], tel.marker_velocity[1], self.max_target_speed)

    def _lead(self, dn, de, tel):
        # The offset expected `lookahead` seconds from now, at the current velocities.
        tn, te = self._target_velocity(tel)
        return dn + (tn - tel.vx) * self.lookahead, de + (te - tel.vy) * self.lookahead

    def _center_tolerance(self, height):
        return max(self.center_min, min(self.center_max, self.center_ratio * height))

    def _descent_rate(self, height):
        # Slower near the ground: a quarter of the height per second, within limits.
        return max(self.final_speed, min(self.descent_speed, 0.25 * height))

    def _hold_altitude_vz(self, tel):
        target_z = self._home[2] - self._search_altitude
        return _clip(self.gain_z * (target_z - tel.z), self.max_speed_z)

    def _velocity(self, dn, de, vz, tel):
        # Close the offset (at most max_speed_xy), on top of moving with the marker.
        vn, ve = _clip_norm(self.gain_xy * dn, self.gain_xy * de, self.max_speed_xy)
        tn, te = self._target_velocity(tel)
        return Output(setpoint=(NAN, NAN, NAN, self._heading()), velocity=(vn + tn, ve + te, vz))

    def _update_centred(self, t, centred_now):
        if not centred_now:
            self._centered_since = None
            return False
        if self._centered_since is None:
            self._centered_since = t
        return t - self._centered_since >= self.center_hold

    def _go_lost(self, t, tel):
        self._lost_from = self.state
        self._hold = (tel.x, tel.y, tel.z)
        self._enter(State.LOST, t)
        return self._lost(t, tel)

    def _heading(self):
        return self._yaw + self.goto_yaw

    def _target(self, north, east, yaw=0.0):
        hx, hy, hz = self._home
        return (hx + north, hy + east, hz - self.takeoff_altitude, self._yaw + yaw)

    def _hold_on_ground(self):
        hx, hy, hz = self._home
        return (hx, hy, hz, self._yaw)

    def _command_due(self, t):
        if t - self._last_command >= self.command_period:
            self._last_command = t
            return True
        return False

    def _start_px4_land(self, t, out, reason):
        if reason:
            self.reason = reason
        self._enter(State.LAND, t)
        self._last_command = t
        out.commands = ['land']
        return out

    def _done(self, t, tel):
        self._enter(State.DONE, t)
        if not tel.armed:
            return Output()
        # PX4 can take minutes to notice the landing and disarm, and that late
        # disarm would hit the next takeoff. We know we're down, so say so
        # (forced, because PX4 refuses a plain disarm until it has noticed).
        self._disarm_repeats = 9  # sent a few times: the link is best-effort
        return Output(commands=['disarm'])

    def _enter(self, state, t):
        self.state = state
        self._stage_start = t
        self._reached_since = None
        self._on_ground_since = None
        self._seen_since = None
        self._centered_since = None
        self._heights = []
        self._cycles = 0

    def _fail(self, reason):
        self.state = State.FAILED
        self.reason = reason
        return Output()
