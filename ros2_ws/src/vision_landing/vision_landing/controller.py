"""Mission state machine. No ROS imports, so it can be unit tested anywhere.

Positions are PX4 local NED metres: x north, y east, z down (altitude is -z).
"""
import math
from dataclasses import dataclass, field
from enum import Enum


class State(Enum):
    WAIT_POSITION = 'wait_position'
    ENGAGE = 'engage'
    TAKEOFF = 'takeoff'
    GOTO = 'goto'
    LAND = 'land'
    DONE = 'done'
    FAILED = 'failed'


@dataclass
class Telemetry:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    heading: float = 0.0
    position_valid: bool = False
    armed: bool = False
    offboard: bool = False  # PX4 is currently in offboard mode
    landed: bool = False


@dataclass
class Output:
    """What to send this cycle. setpoint is (x, y, z, yaw), or None to send nothing."""
    setpoint: tuple = None
    commands: list = field(default_factory=list)  # 'offboard', 'arm', 'land', 'disarm'


class MissionController:
    def __init__(self, takeoff_altitude=5.0, goto_north=5.0, goto_east=0.0,
                 tolerance=0.3, hold_seconds=2.0, engage_cycles=10,
                 command_period=1.0, engage_timeout=20.0, stage_timeout=60.0,
                 land_timeout=150.0, ground_tolerance=0.15, goto_yaw=0.0,
                 hover_seconds=None):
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
        if self.state in (State.TAKEOFF, State.GOTO, State.LAND):
            if not tel.armed and self.state is not State.LAND:
                return self._fail('disarmed unexpectedly')
            if not tel.offboard and self.state is not State.LAND:
                return self._fail('left offboard mode')

        if self.state is State.ENGAGE:
            return self._engage(t, tel)
        if self.state is State.TAKEOFF:
            return self._fly(t, tel, self._target(0.0, 0.0), State.GOTO, self.hold_seconds)
        if self.state is State.GOTO:
            return self._fly(t, tel, self._target(*self.goto_offset, yaw=self.goto_yaw),
                             State.LAND, self.hover_seconds)
        return self._land(t, tel)

    # -- states ---------------------------------------------------------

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
        else:
            self._reached_since = None
        if self.state is not next_state and t - self._stage_start > self.stage_timeout:
            self.reason = f'{self.state.value} timed out, landing'
            self._enter(State.LAND, t)
            self._last_command = t
            out.commands = ['land']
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
            self._enter(State.DONE, t)
            if not tel.armed:
                return Output()
            # PX4 can take minutes to notice the landing and disarm, and that late
            # disarm would hit the next takeoff. We know we're down, so say so
            # (forced, because PX4 refuses a plain disarm until it has noticed).
            self._disarm_repeats = 9  # sent a few times: the link is best-effort
            return Output(commands=['disarm'])
        if t - self._stage_start > self.land_timeout:
            return self._fail('landing timed out')
        out = Output(setpoint=self._target(*self.goto_offset, yaw=self.goto_yaw))
        # Keep asking until PX4 has left offboard, so a dropped command can't strand us.
        if tel.offboard and self._command_due(t):
            out.commands = ['land']
        return out

    # -- helpers --------------------------------------------------------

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

    def _enter(self, state, t):
        self.state = state
        self._stage_start = t
        self._reached_since = None
        self._on_ground_since = None
        self._cycles = 0

    def _fail(self, reason):
        self.state = State.FAILED
        self.reason = reason
        return Output()
