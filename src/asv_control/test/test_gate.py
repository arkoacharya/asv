"""Actuator gate core (T-203): who may drive, what is sent, and everything that ends it."""
import math
import os

import pytest
import yaml
from asv_control.core.gate import (ENGAGED, ENGAGING, IDLE, NOCHANGE, SW_DRIVING, SW_LOCKED, SW_PILOT,
                                   SW_REFUSED, SW_SILENT, ActuatorGate, Axis, GateConfig, Vehicle)

HERE = os.path.dirname(os.path.abspath(__file__))
BOAT = os.path.join(HERE, '..', '..', 'asv_bringup', 'config', 'boat', 'vehicle.yaml')


@pytest.fixture(scope='module')
def vehicle():
    with open(BOAT) as f:
        return Vehicle.from_dict(yaml.safe_load(f))


class Boat:
    """The gate plus a small model of the Pixhawk and its switch script, at 50 Hz."""

    def __init__(self, vehicle, **cfg):
        self.g = ActuatorGate(vehicle, GateConfig(**cfg))
        self.t = 100.0
        self.ch6, self.armed, self.link, self.practice = 1000, True, True, False
        self.mode = 'MANUAL'
        self.force_mode = self.force_sw = None
        self.script = self.rc = True
        self.cmds = {}
        self.sent = -math.inf
        self.log, self.events, self.o = [], [], None

    def run(self, seconds):
        for _ in range(int(round(seconds * 50))):
            self.t += 0.02
            low = self.ch6 is not None and self.ch6 < 1200
            jet = not low and (self.ch6 is not None or self.practice)
            driving = jet and self.t - self.sent < 0.4
            sw = SW_PILOT if low else SW_LOCKED if not jet else SW_DRIVING if driving else SW_SILENT
            sw = sw if self.force_sw is None else self.force_sw
            self.mode = self.force_mode or ('MANUAL' if low or driving else 'HOLD')
            tick = int(round(self.t * 50))
            if self.link and tick % 5 == 0:
                self.g.on_state(self.t, True, self.armed, self.mode)
            if self.rc and tick % 3 == 0:
                self.g.on_rc(self.t, [1500] * 5 + [self.ch6] if self.ch6 else [])
            if self.script and tick % 5 == 0:
                self.g.on_switch(self.t, sw + (10 if self.practice else 0))
            for src, (axes, shadow) in self.cmds.items():
                self.g.on_command(self.t, *axes, source=src, shadow=shadow)
            self.o = self.g.step(self.t)
            if self.o.pwm is not None:
                self.sent = self.t
            if self.o.event:
                self.events.append(self.o.event[0])
            self.log.append(self.o)
        return self.o


@pytest.fixture
def boat(vehicle):
    return Boat(vehicle)


@pytest.fixture
def engaged(boat):
    boat.run(1)
    boat.ch6 = 2000
    assert boat.run(1).state == ENGAGED
    boat.log.clear()
    return boat


# ------------------------------------------------------------------ scaling
def ardupilot_reads(ax, pwm):
    """RC_Channel::pwm_to_angle_dz, normalised."""
    hi, lo = ax.trim + ax.dz, ax.trim - ax.dz
    return (pwm - hi) / (ax.max - hi) if pwm > hi else (pwm - lo) / (lo - ax.min) if pwm < lo else 0.0


def test_scaling_is_the_inverse_of_ardupilots(vehicle):
    for ax in (vehicle.steering, vehicle.throttle, vehicle.lateral):
        assert ax.pwm(0.0) == ax.trim and ax.pwm(1.0) == ax.max and ax.pwm(-1.0) == ax.min
        assert ax.pwm(5.0) == ax.max
        for x in (-0.9, -0.31, -0.02, 0.02, 0.4, 0.77):
            assert ardupilot_reads(ax, ax.pwm(x)) == pytest.approx(x, abs=0.002)


def test_the_boat_file_is_the_vehicle_mapping(vehicle):
    """One mapping (T-414): the gate reads the file the console's Vehicle view writes."""
    from asv_common import vehicle as mapping
    cfg, problems = mapping.load(BOAT)
    assert problems == [] and Vehicle.from_mapping(cfg) == vehicle
    assert (vehicle.steering.channel, vehicle.throttle.channel, vehicle.lateral.channel, vehicle.takeover_channel) == (1, 3, 4, 6)
    assert (vehicle.throttle.min, vehicle.throttle.trim, vehicle.throttle.max, vehicle.throttle.dz) == (1064, 1500, 1958, 30)
    cfg.rc_calibration.pop(3)
    with pytest.raises(ValueError, match='Vehicle view'):
        Vehicle.from_mapping(cfg)


def test_a_reversed_stick_is_sent_reversed_and_matches_the_mapping_model():
    """RCn_REVERSED turns overrides round too, so the gate sends -x; same numbers as the panel's model."""
    from asv_common import vehicle as mapping
    for rev in (False, True):
        ax = Axis(1, 1049, 1499, 1951, 30, rev)
        cal = mapping.Calibration(1049, 1499, 1951, 30)
        for x in (-1.0, -0.6, -0.05, 0.05, 0.3, 0.99, 1.0):
            assert ax.pwm(x) == mapping.stick_pwm(x, cal, rev)
            read = ardupilot_reads(ax, ax.pwm(x)) * (-1 if rev else 1)
            assert read == pytest.approx(x, abs=0.003)
        assert ax.pwm(0.0) == 1499
    assert Axis(1, 1049, 1499, 1951, 30, True).pwm(0.5) == Axis(1, 1049, 1499, 1951, 30).pwm(-0.5)


def test_a_new_mapping_is_taken_only_while_idle(engaged):
    b = engaged
    v = b.g.v
    moved = Vehicle(v.steering, v.throttle, v.lateral, takeover_channel=7)
    ok, msg = b.g.set_vehicle(b.t, moved)
    assert not ok and 'idle' in msg and b.g.v is v
    b.g.disengage(b.t, 'test')
    b.run(0.5)
    ok, msg = b.g.set_vehicle(b.t, moved)
    assert ok and b.g.v is moved and 'takeover RC7' in msg
    assert b.g._pos is None                          # the old channel's position is forgotten


def test_the_throttle_trim_that_drove_the_boat_is_refused():
    with pytest.raises(ValueError, match='bottom'):
        Axis(3, 1064, 1064, 1958, 30)
    with pytest.raises(ValueError, match='four different'):
        a = Axis(1, 1100, 1500, 1900)
        Vehicle(a, a, Axis(4, 1100, 1500, 1900))


def test_signs_and_untouched_channels(engaged):
    b, v = engaged, engaged.g.v
    b.cmds['dp'] = ((0.5, 0.5, 0.5), False)          # forward, left, counter-clockwise
    st, th, lat = b.run(0.2).pwm
    assert th > v.throttle.trim and st < v.steering.trim and lat < v.lateral.trim   # ArduPilot: right is +
    ch = b.g.channels((st, th, lat))
    assert (ch[0], ch[2], ch[3]) == (st, th, lat) and len(ch) == 18
    assert all(c == NOCHANGE for i, c in enumerate(ch) if i not in (0, 2, 3))


# ------------------------------------------------------------------ engaging
def test_sends_nothing_until_engaged(boat):
    boat.cmds['dp'] = ((0.5, 0, 0), False)
    boat.run(3)
    assert all(o.pwm is None and o.state == IDLE for o in boat.log)


def test_switch_high_at_start_does_not_engage(vehicle):
    b = Boat(vehicle)
    b.ch6 = 2000
    assert b.run(5).state == IDLE


def test_low_to_high_engages_through_neutral(boat):
    boat.run(1)
    boat.ch6 = 2000
    o = boat.run(1)
    assert o.state == ENGAGED and boat.events == ['gate.engaging', 'gate.engaged']
    assert all(x.neutral for x in boat.log if x.pwm)


def test_engage_on_switch_can_be_turned_off(vehicle):
    b = Boat(vehicle, engage_on_switch=False)
    b.run(1)
    b.ch6 = 2000
    assert b.run(2).state == IDLE
    assert b.g.engage(b.t)[0] and b.run(1).state == ENGAGED


def test_waits_for_arming_then_gives_up(boat):
    boat.armed = False
    boat.run(1)
    boat.ch6 = 2000
    o = boat.run(10)
    assert o.state == ENGAGING and 'armed' in o.reason and o.neutral
    o = boat.run(25)
    assert o.state == IDLE and 'gave up' in o.reason
    boat.armed = True
    assert boat.run(5).state == IDLE                 # arming later does not start anything


def test_practice_without_transmitter(vehicle):
    b = Boat(vehicle)
    b.ch6, b.practice = None, True
    assert b.run(3).state == IDLE
    assert b.g.engage(b.t, 'operator')[0] and b.run(1).state == ENGAGED
    c = Boat(vehicle)                                # competition: locked
    c.ch6 = None
    c.run(1)
    c.g.engage(c.t)
    o = c.run(5)
    assert o.state == ENGAGING and 'transmitter' in o.reason and o.neutral


@pytest.mark.parametrize('setup, word', [
    (lambda b: setattr(b, 'link', False), 'link'),
    (lambda b: setattr(b, 'script', False), 'script'),
    (lambda b: setattr(b, 'force_sw', SW_REFUSED), 'PILOT_STEER_TYPE'),
    (lambda b: setattr(b, 'ch6', 1000), 'pilot'),
    (lambda b: b.g.on_supervisor(True, 'low battery'), 'low battery'),
])
def test_engage_refused_with_the_reason(vehicle, setup, word):
    b = Boat(vehicle)
    b.ch6 = 2000
    b.run(1)
    setup(b)
    b.run(5)
    ok, why = b.g.engage(b.t)
    assert not ok and word in why and b.run(1).state == IDLE


# ------------------------------------------------------------------ driving
def test_follows_fresh_commands_and_goes_neutral_when_they_stop(engaged):
    engaged.cmds['dp'] = ((0.4, 0, 0), False)
    assert engaged.run(0.5).axes == (0.4, 0, 0)
    engaged.cmds.clear()
    o = engaged.run(0.3)
    assert o.state == ENGAGED and o.neutral and 'no command' in o.reason


@pytest.mark.parametrize('axes, shadow, word', [
    ((0.4, 0, 0), True, 'shadow'), ((float('nan'), 0, 0), False, 'finite'), ((float('inf'), 0, 0), False, 'finite')])
def test_never_sends_these(engaged, axes, shadow, word):
    engaged.cmds['dp'] = (axes, shadow)
    o = engaged.run(0.5)
    assert o.neutral and word in o.reason and all(x.neutral for x in engaged.log)


def test_old_command_is_stale_even_if_it_arrives_now(engaged):
    for _ in range(20):
        engaged.g.on_command(engaged.t, 0.5, 0, 0, 'dp', age_s=1.0)
        assert engaged.run(0.02).neutral


def test_two_programs_at_once_means_neutral(engaged):
    engaged.cmds['dp'] = ((0.4, 0, 0), False)
    engaged.cmds['other'] = ((-0.4, 0, 0), False)
    o = engaged.run(0.5)
    assert o.neutral and 'two programs' in o.reason
    del engaged.cmds['other']
    assert engaged.run(0.5).axes == (0.4, 0, 0)


def test_limit_and_shadow_gate(vehicle):
    for cfg, want in ((dict(limit=0.3), (0.3, -0.3, 0.1)), (dict(shadow=True), (0.0, 0.0, 0.0))):
        b = Boat(vehicle, **cfg)
        b.run(1)
        b.ch6 = 2000
        b.run(1)
        b.cmds['dp'] = ((0.9, -0.9, 0.1), False)
        assert b.run(0.5).axes == want


def test_neutral_as_soon_as_the_pixhawk_goes_quiet(engaged):
    """MAVROS crashed: nothing but neutral may be waiting in a queue when it comes back."""
    engaged.cmds['dp'] = ((0.4, 0, 0), False)
    engaged.run(0.5)
    engaged.rc = False
    assert engaged.run(0.45).neutral and engaged.o.state == ENGAGED
    engaged.rc = True
    assert engaged.run(0.2).axes == (0.4, 0, 0)


# ------------------------------------------------------------------ letting go
@pytest.mark.parametrize('change, within, word', [
    (lambda b: setattr(b, 'ch6', 1000), 0.2, 'pilot'),
    (lambda b: setattr(b, 'armed', False), 0.3, 'disarmed'),
    (lambda b: setattr(b, 'force_mode', 'GUIDED'), 0.3, 'GUIDED'),
    (lambda b: setattr(b, 'force_mode', 'HOLD'), 1.8, 'holding'),
    (lambda b: setattr(b, 'link', False), 3.8, 'link'),
    (lambda b: setattr(b, 'script', False), 3.3, 'script'),
    (lambda b: setattr(b, 'rc', False), 2.3, 'RC data'),
    (lambda b: b.g.on_supervisor(True), 0.1, 'STOP'),
    (lambda b: setattr(b.g, 'rivals', 1), 0.1, 'another program'),
    (lambda b: b.g.disengage(b.t, 'operator'), 0.1, 'operator'),
])
def test_everything_that_ends_it_latches(engaged, change, within, word):
    b = engaged
    b.cmds['dp'] = ((0.4, 0, 0), False)
    b.run(1)
    change(b)
    o = b.run(within)
    assert o.state == IDLE and word in o.reason
    b.run(1)
    assert b.o.pwm is None                           # silent, after a short neutral
    b.ch6, b.armed, b.force_mode, b.link, b.script, b.rc = b.ch6, True, None, True, True, True
    b.g.on_supervisor(False)
    b.g.rivals = 0
    assert b.run(10).state == IDLE                   # the cause is gone: still nothing until engaged


def test_goes_neutral_before_it_goes_silent(engaged):
    engaged.cmds['dp'] = ((0.8, 0, 0), False)
    engaged.run(0.5)
    engaged.g.disengage(engaged.t)
    engaged.log.clear()
    engaged.run(0.6)
    sent = [o for o in engaged.log if o.pwm is not None]
    assert 10 <= len(sent) <= 20 and all(o.neutral for o in sent)


def test_a_short_hold_on_the_pixhawk_is_ridden_out_with_neutral(engaged):
    b = engaged
    b.cmds['dp'] = ((0.4, 0, 0), False)
    b.run(0.5)
    b.force_mode = 'HOLD'
    assert b.run(0.8).neutral and b.o.state == ENGAGED
    b.force_mode = None
    assert b.run(0.5).axes == (0.4, 0, 0)


def test_the_old_task_never_resumes_after_a_takeover(engaged):
    b = engaged
    b.cmds['dp'] = ((0.4, 0, 0), False)
    b.run(1)
    b.ch6 = 1000
    b.run(1)
    b.ch6 = 2000                                     # back to the Jetson, the old task still commands
    o = b.run(3)
    assert o.state == ENGAGING and 'dp is already commanding' in o.reason and o.neutral
    b.cmds.clear()                                   # it has been stopped
    o = b.run(1)
    assert o.state == ENGAGED and o.neutral
