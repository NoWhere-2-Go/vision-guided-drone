"""Drives the controller against a crude fake drone. Run: python3 -m pytest test"""
from vision_landing.controller import MissionController, State, Telemetry

DT = 0.05


class FakeDrone:
    """Follows the position setpoint at a limited speed; lands on request."""

    def __init__(self, speed=2.0):
        self.tel = Telemetry(position_valid=True)
        self.speed = speed
        self.target = None
        self.landing = False
        self.engage_ok = True

    def apply(self, out):
        if out.setpoint:
            self.target = out.setpoint
        for command in out.commands:
            if command == 'offboard' and self.engage_ok:
                self.tel.offboard = True
            elif command == 'arm' and self.engage_ok:
                self.tel.armed = True
            elif command == 'land':
                self.tel.offboard = False
                self.landing = True
            elif command == 'disarm':
                self.tel.armed = False

    def move(self):
        t = self.tel
        if self.landing and t.armed:
            t.z = min(t.z + self.speed * DT, 0.0)
            if t.z >= 0.0:
                t.landed, t.armed = True, False
        elif self.target and t.armed and t.offboard:
            for axis, goal in zip('xyz', self.target[:3]):
                step = max(-self.speed * DT, min(self.speed * DT, goal - getattr(t, axis)))
                setattr(t, axis, getattr(t, axis) + step)


def run(controller, drone, seconds=200.0, until=None):
    t, trace = 0.0, []
    while t < seconds and not controller.finished:
        out = controller.step(t, drone.tel)
        drone.apply(out)
        drone.move()
        trace.append(controller.state)
        if until and until(drone, controller):
            break
        t += DT
    return trace


def test_full_mission_visits_states_in_order_and_lands():
    drone = FakeDrone()
    controller = MissionController(takeoff_altitude=5.0, goto_north=4.0, goto_east=-3.0)
    trace = run(controller, drone)
    order = [s for i, s in enumerate(trace) if i == 0 or trace[i - 1] is not s]
    assert order == [State.ENGAGE, State.TAKEOFF, State.GOTO, State.LAND, State.DONE]
    assert drone.tel.landed and not drone.tel.armed


def test_offsets_are_relative_to_the_start_in_ned():
    drone = FakeDrone()
    drone.tel.x, drone.tel.y, drone.tel.z = 10.0, 20.0, -0.5
    controller = MissionController(takeoff_altitude=5.0, goto_north=4.0, goto_east=-3.0)
    run(controller, drone, until=lambda d, c: c.state is State.LAND)
    assert abs(drone.tel.x - 14.0) < 0.5
    assert abs(drone.tel.y - 17.0) < 0.5
    assert abs(drone.tel.z - (-5.5)) < 0.5  # 5 m above the start, so z is negative


def test_does_not_command_until_position_is_valid():
    controller = MissionController()
    out = controller.step(0.0, Telemetry(position_valid=False))
    assert out.setpoint is None and not out.commands


def test_streams_setpoints_before_requesting_offboard_and_arm():
    controller = MissionController(engage_cycles=10)
    tel = Telemetry(position_valid=True)
    for i in range(9):
        out = controller.step(i * DT, tel)
        assert out.setpoint is not None and not out.commands
    out = controller.step(9 * DT, tel)
    assert out.commands == ['offboard', 'arm']


def test_arming_failure_gives_up():
    drone = FakeDrone()
    drone.engage_ok = False
    controller = MissionController(engage_timeout=5.0)
    run(controller, drone)
    assert controller.state is State.FAILED
    assert 'arm' in controller.reason


def test_stops_sending_if_px4_leaves_offboard_mid_flight():
    drone = FakeDrone()
    controller = MissionController()
    run(controller, drone, until=lambda d, c: c.state is State.GOTO)
    drone.tel.offboard = False  # e.g. a failsafe took over
    out = controller.step(100.0, drone.tel)
    assert controller.state is State.FAILED
    assert out.setpoint is None and not out.commands


def test_slow_climb_aborts_to_landing():
    drone = FakeDrone(speed=0.05)
    controller = MissionController(stage_timeout=10.0)
    trace = run(controller, drone, until=lambda d, c: c.state is State.LAND)
    assert trace[-1] is State.LAND
    assert 'timed out' in controller.reason


def test_landing_that_takes_a_minute_still_completes():
    class SlowLanding(FakeDrone):
        def move(self):
            if self.landing and self.tel.armed:
                self.tel.z = min(self.tel.z + 0.06 * DT, 0.0)  # 5 m takes ~83 s
                if self.tel.z >= 0.0:
                    self.tel.landed, self.tel.armed = True, False
            else:
                super().move()

    controller = MissionController()
    run(controller, SlowLanding(), seconds=400.0)
    assert controller.state is State.DONE


def test_landing_gives_up_after_the_land_timeout():
    drone = FakeDrone(speed=0.001)
    controller = MissionController(land_timeout=20.0)
    run(controller, drone, until=lambda d, c: c.state is State.LAND)
    drone.tel.z = -5.0  # stuck in the air: never descends
    drone.speed = 0.0
    run(controller, drone, seconds=400.0)
    assert controller.state is State.FAILED and 'landing' in controller.reason


def test_touchdown_counts_even_if_px4_never_reports_landed():
    class NeverReportsLanded(FakeDrone):
        def move(self):
            was_armed = self.tel.armed
            super().move()
            self.tel.landed = False
            self.tel.armed = was_armed  # PX4 never disarms or reports landed

    drone = NeverReportsLanded()
    controller = MissionController()
    run(controller, drone, seconds=300.0)
    assert controller.state is State.DONE
    assert not drone.tel.landed  # PX4 never said landed; we finished on height alone


def test_brief_touch_of_the_ground_is_not_touchdown():
    controller = MissionController(hold_seconds=3.0)
    drone = FakeDrone()
    run(controller, drone, until=lambda d, c: c.state is State.LAND)
    drone.tel.z = -2.0
    controller.step(100.0, drone.tel)
    drone.tel.z = -0.02  # near the ground for 1 s only, then up again
    controller.step(101.0, drone.tel)
    drone.tel.z = -2.0
    controller.step(102.0, drone.tel)
    drone.tel.z = -0.02
    controller.step(103.0, drone.tel)
    assert controller.state is State.LAND


def test_disarms_after_a_touchdown_px4_has_not_noticed_yet():
    class NeverReportsLanded(FakeDrone):
        def move(self):
            was_armed = self.tel.armed
            super().move()
            self.tel.landed = False
            self.tel.armed = was_armed

    drone = NeverReportsLanded()
    controller = MissionController()
    run(controller, drone, seconds=300.0)
    assert controller.state is State.DONE and not controller.settled
    sent = []
    for i in range(20):
        sent += controller.step(1000.0 + i, drone.tel).commands
    assert sent.count('disarm') >= 5
    assert controller.settled


def test_no_disarm_command_if_px4_already_disarmed():
    drone = FakeDrone()
    controller = MissionController()
    run(controller, drone)
    assert controller.state is State.DONE and controller.settled
    assert controller.step(1000.0, drone.tel).commands == []
