"""Guidance core (asv_guidance.core.reference): progress, speed, heading lock state machine, holds.

The boat here is ideal: it is exactly where the reference puts it and moves with the reference's
velocity feed-forward. That isolates guidance logic from control; the closed-loop tests in asv_sim
repeat the important cases with the hull model, waves and the DP controller.
"""
import math

import pytest

from asv_guidance.core.reference import (HEADING_FREE, HEADING_HOLD, HEADING_LOCKED, LOCKED, POSITION_FREE,
                                         POSITION_HOLD, POSITION_TRACK, TURNING, UNLOCKED, GuidanceConfig, Nav,
                                         ReferenceGenerator)

DT = 0.02


class IdealBoat:
    def __init__(self, x=0.0, y=0.0, psi=0.0):
        self.x, self.y, self.psi, self.r = x, y, psi, 0.0

    def nav(self):
        return Nav(self.x, self.y, self.psi, self.r)

    def follow(self, ref):
        if ref is None:
            return
        c, s = math.cos(ref.psi), math.sin(ref.psi)
        vx, vy = c * ref.vx - s * ref.vy, s * ref.vx + c * ref.vy
        self.x = ref.x + vx * DT
        self.y = ref.y + vy * DT
        self.r = ref.r
        if ref.heading_mode != HEADING_FREE:
            self.psi = ref.psi


def run(gen, boat, T, t0=0.0, disturb=None):
    """Step guidance for T seconds. Returns a list of (t, ref, status)."""
    out = []
    for k in range(int(round(T / DT))):
        t = t0 + k * DT
        if disturb:
            disturb(boat, t)
        ref, st = gen.step(boat.nav(), t, DT)
        boat.follow(ref)
        out.append((t, ref, st))
    return out


def events(log, kind=None):
    ev = [(t, e) for t, _, st in log for e in st.events]
    return [(t, k, m) for t, (k, m) in ev if kind is None or k == kind]


def lock_states(log):
    return [st.lock for _, _, st in log]


# ---------------------------------------------------------------------------- paths

def test_long_leg_locks_after_settling_and_freezes_feed_forward():
    gen, boat = ReferenceGenerator(), IdealBoat()
    assert gen.follow([(30.0, 0.0)], start=(0.0, 0.0), speed=0.8) == ''
    log = run(gen, boat, 50.0)
    locks = events(log, 'heading_lock.locked')
    assert len(locks) == 1
    assert locks[0][0] >= gen.c.settle_s - 1e-6               # not before the settle time
    assert '30' in locks[0][2] or 'straight leg 1' in locks[0][2]
    locked = [(r, st) for _, r, st in log if st.lock == LOCKED and r is not None]
    assert locked, 'never locked'
    for r, st in locked:
        assert r.heading_mode == HEADING_LOCKED
        assert r.r == 0.0                                     # no yaw-rate feed-forward while locked
        assert r.psi == pytest.approx(st.lock_heading)
        assert r.position_mode == POSITION_TRACK
    assert log[-1][2].mode == 'DONE' and log[-1][2].done
    assert len(events(log, 'guidance.arrived')) == 1          # once, not every step after
    assert len(events(log, 'heading_lock.unlocked')) == 1     # 'path finished', once


def test_legs_shorter_than_lock_min_never_lock():
    gen, boat = ReferenceGenerator(), IdealBoat()
    side = 6.0                                               # 7.5 s per leg at 0.8 m/s, under 10 s
    gen.follow([(side, 0), (side, side), (0, side), (0, 0)], start=(0, 0), speed=0.8)
    log = run(gen, boat, 60.0)
    assert log[-1][2].done
    assert LOCKED not in lock_states(log)
    assert not events(log, 'heading_lock.locked')


def test_long_leg_at_high_speed_is_too_short_in_time():
    """The rule is seconds, not metres: 20 m at 2.5 m/s is 8 s."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(20.0, 0.0)], start=(0, 0), speed=2.5)
    log = run(gen, boat, 20.0)
    assert LOCKED not in lock_states(log)


def test_square_turns_before_each_corner_then_relocks():
    gen, boat = ReferenceGenerator(), IdealBoat()
    side = 15.0
    wps = [(side, 0), (side, side), (0, side), (0, 0)]
    gen.follow(wps, start=(0, 0), speed=0.8)
    log = run(gen, boat, 120.0)
    assert log[-1][2].done
    locks = events(log, 'heading_lock.locked')
    turns = events(log, 'heading_lock.turning')
    assert len(locks) == 4                                   # every 15 m leg lasts > 10 s
    assert len(turns) == 3                                   # before each of the 3 corners
    # each TURNING starts on the leg before the corner, while the corner is still ahead
    for t_turn, _, msg in turns:
        st = next(st for t, _, st in log if t == t_turn)
        corner = gen.cum[st.segment + 1]
        assert corner - st.progress > 0.05, msg
    # the order is LOCKED, TURNING, UNLOCKED, LOCKED, ... (no flicker between states)
    seq = [k.split('.')[1] for _, k, _ in events(log) if k.startswith('heading_lock.')]
    assert seq == ['locked', 'turning', 'unlocked'] * 3 + ['locked', 'unlocked']
    # in a turn the heading slews at the configured rate, never steps
    psis = [r.psi for _, r, _ in log if r is not None]
    steps = [abs(math.remainder(b - a, 2 * math.pi)) for a, b in zip(psis, psis[1:])]
    assert max(steps) <= gen.c.turn_rate * DT + 1e-9


def test_progress_is_monotone_on_a_path_that_doubles_back():
    """Out and back 1.5 m apart: the closest point on the return leg is nearer than the one on
    the outward leg at times, but progress may only move forward within its window."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(20, 0), (20, 1.5), (0, 1.5)], start=(0, 0), speed=0.8)
    log = run(gen, boat, 80.0)
    prog = [st.progress for _, _, st in log if st.mode == 'FOLLOW']
    assert all(b >= a - 1e-9 for a, b in zip(prog, prog[1:]))
    assert log[-1][2].done


def test_speed_profile_brakes_into_the_goal():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(20.0, 0.0)], start=(0, 0), speed=0.8)
    log = run(gen, boat, 40.0)
    sp = [(st.remaining, st.speed_ref) for _, _, st in log if st.mode == 'FOLLOW']
    for rem, u in sp:
        assert u <= math.sqrt(2 * gen.c.a_dec * max(rem, 0.0)) + 1e-9
    assert max(u for _, u in sp) == pytest.approx(0.8)


def test_boat_exactly_on_a_corner_moves_on_to_the_next_leg():
    gen = ReferenceGenerator()
    gen.follow([(10, 0), (10, 10)], start=(0, 0), speed=0.8)
    for x in (2.0, 5.0, 8.0, 9.9):                           # progress window: walk there
        gen.step(Nav(x, 0.0, 0.0), 0.0, DT)
    ref, st = gen.step(Nav(10.0, 0.0, 0.0), 0.0, DT)
    assert st.segment == 1


def test_cross_track_error_slows_the_boat():
    gen = ReferenceGenerator()
    gen.follow([(30.0, 0.0)], start=(0, 0), speed=0.8)
    _, st_on = gen.step(Nav(5.0, 0.0, 0.0), 0.0, DT)
    gen2 = ReferenceGenerator()
    gen2.follow([(30.0, 0.0)], start=(0, 0), speed=0.8)
    _, st_off = gen2.step(Nav(5.0, 1.0, 0.0), 0.0, DT)
    assert st_off.cross_track == pytest.approx(1.0)            # left of the path is + (REP-103)
    assert st_off.speed_ref == pytest.approx(st_on.speed_ref * (1 - 1.0 / gen.c.xt_slow))


def test_lock_disabled_per_goal_and_by_config():
    for gen, kw in ((ReferenceGenerator(), dict(heading_lock=False)),
                    (ReferenceGenerator(GuidanceConfig(lock_enabled=False)), {})):
        boat = IdealBoat()
        gen.follow([(30.0, 0.0)], start=(0, 0), speed=0.8, **kw)
        assert LOCKED not in lock_states(run(gen, boat, 45.0))


def test_push_breaks_a_path_lock():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(40.0, 0.0)], start=(0, 0), speed=0.8)

    def shove(b, t):                                         # 20 deg off for 3 s at t = 15 s
        if 15.0 <= t < 18.0:
            b.psi = math.radians(20)
    log = run(gen, boat, 30.0, disturb=shove)
    unl = events(log, 'heading_lock.unlocked')
    assert unl and 'pushed' in unl[0][2]
    t_break = unl[0][0]
    assert 15.0 + gen.c.break_s <= t_break < 18.0            # filtered error > 12 deg for 1 s


def test_replan_keeps_lock_within_tolerance_and_drops_it_beyond():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(60.0, 0.0)], start=(0, 0), speed=0.8)
    log = run(gen, boat, 15.0)
    assert log[-1][2].lock == LOCKED
    t = 15.0
    # small change: 2 deg, keeps the lock and the frozen heading
    end = (boat.x + 40 * math.cos(math.radians(2)), boat.y + 40 * math.sin(math.radians(2)))
    gen.follow([end], start=(boat.x, boat.y), speed=0.8, keep_lock=True)
    log = run(gen, boat, 2.0, t0=t)
    assert all(st.lock == LOCKED for _, _, st in log)
    assert log[-1][2].lock_heading == pytest.approx(0.0)
    assert log[-1][2].lock_reason == 'kept through a re-plan'
    # same 1 m to the side over a long leg: also kept (OmniX side-steps)
    end = (boat.x + 20, boat.y + 0.9)
    gen.follow([end], start=(boat.x, boat.y), speed=0.8, keep_lock=True)
    assert run(gen, boat, 1.0, t0=t + 2)[-1][2].lock == LOCKED
    # big change: 45 deg, drops the lock with an event, and the reference slews rather than steps
    psi_before = gen.psi_ref
    end = (boat.x + 30 * math.cos(math.radians(45)), boat.y + 30 * math.sin(math.radians(45)))
    gen.follow([end], start=(boat.x, boat.y), speed=0.8, keep_lock=True)
    log = run(gen, boat, 1.0, t0=t + 3)
    assert any(k == 'heading_lock.unlocked' and 'leaves' in m for _, k, m in events(log))
    assert log[0][1].psi == pytest.approx(psi_before + gen.c.turn_rate * DT, abs=1e-6)


def test_replan_without_keep_lock_starts_fresh():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(60.0, 0.0)], start=(0, 0), speed=0.8)
    run(gen, boat, 15.0)
    gen.follow([(boat.x + 40, boat.y)], start=(boat.x, boat.y), speed=0.8)
    assert gen.lock == UNLOCKED


def test_refuses_a_path_with_no_length():
    gen = ReferenceGenerator()
    assert 'no length' in gen.follow([(0.0, 0.0)], start=(0.0, 0.0))
    assert gen.mode == 'IDLE'


def test_hold_at_end_carries_the_lock():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(30.0, 0.0)], start=(0, 0), speed=0.8, hold_at_end=True)
    log = run(gen, boat, 55.0)
    st = log[-1][2]
    assert st.mode == 'HOLD' and not st.done
    assert st.lock == LOCKED and st.lock_reason == 'carried into the hold'
    assert not events(log, 'heading_lock.unlocked')


# ---------------------------------------------------------------------------- holds

def test_hold_locks_after_ten_settled_seconds():
    gen, boat = ReferenceGenerator(), IdealBoat(2.0, 3.0, 1.0)
    gen.hold(2.0, 3.0, 1.0)
    log = run(gen, boat, 15.0)
    locks = events(log, 'heading_lock.locked')
    assert len(locks) == 1
    assert gen.c.lock_min_s - DT <= locks[0][0] <= gen.c.lock_min_s + gen.c.settle_s + 0.1
    r = log[-1][1]
    assert r.heading_mode == HEADING_LOCKED and r.position_mode == POSITION_HOLD
    assert (r.x, r.y, r.psi) == (2.0, 3.0, 1.0)


def test_hold_history_restarts_when_off_heading():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def wobble(b, t):                                        # off by 10 deg from 4 to 6 s
        b.psi = math.radians(10) if 4.0 <= t < 6.0 else b.psi
    log = run(gen, boat, 20.0, disturb=wobble)
    t_lock = events(log, 'heading_lock.locked')[0][0]
    assert t_lock >= 6.0 + gen.c.lock_min_s - 0.5


def test_hold_history_survives_a_wave_spike_inside_the_history_band():
    """Hysteresis: 7 deg for 2 s leaves the settle band (5 deg) but not the history band (8 deg),
    so the 10 s count goes on and the lock comes on time."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def spike(b, t):
        b.psi = math.radians(7) if 4.0 <= t < 6.0 else b.psi
    log = run(gen, boat, 15.0, disturb=spike)
    assert any(st.lock == UNLOCKED for t, _, st in log if 5.5 < t < 6.0)
    t_lock = events(log, 'heading_lock.locked')[0][0]
    assert t_lock <= gen.c.lock_min_s + 0.1


def test_push_breaks_a_hold_lock_and_it_relocks():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def shove(b, t):
        if 12.0 <= t < 15.0:
            b.psi = math.radians(25)
    log = run(gen, boat, 40.0, disturb=shove)
    seq = [k for _, k, _ in events(log) if k.startswith('heading_lock.')]
    assert seq == ['heading_lock.locked', 'heading_lock.unlocked', 'heading_lock.locked']


def test_hold_heading_alone_lets_the_boat_drift():
    gen, boat = ReferenceGenerator(), IdealBoat(5.0, 5.0, 0.3)
    gen.hold(0.0, 0.0, 0.3, hold_position=False, hold_heading=True)

    def drift(b, t):
        b.x += 0.01                                          # 0.5 m/s current
    log = run(gen, boat, 12.0, disturb=drift)
    for _, r, st in log:
        assert r.position_mode == POSITION_FREE
        assert r.heading_mode in (HEADING_HOLD, HEADING_LOCKED)
        assert r.psi == pytest.approx(0.3)
        assert st.position_error == 0.0                      # no position goal, no error
    assert events(log, 'heading_lock.locked')                # the lock still works on heading alone


def test_hold_position_alone_never_locks_and_frees_the_bow():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(1.0, 2.0, 0.0, hold_position=True, hold_heading=False)

    def swing(b, t):
        b.psi = 0.5 * math.sin(t)
    def shift(b, t):
        swing(b, t)
        if t > 5.0:
            b.x = 1.5                                        # 0.5 m off: the error must show
    log = run(gen, boat, 15.0, disturb=shift)
    assert log[-1][2].position_error == pytest.approx(0.5)
    for _, r, st in log:
        assert r.heading_mode == HEADING_FREE and r.position_mode == POSITION_HOLD
        assert (r.x, r.y) == (1.0, 2.0)
        assert st.heading_error == pytest.approx(0.0)
        assert st.lock == UNLOCKED


def test_hold_needs_at_least_one_axis():
    with pytest.raises(ValueError):
        ReferenceGenerator().hold(0, 0, 0, hold_position=False, hold_heading=False)


def test_stop_goes_idle_and_unlocks():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0, 0, 0)
    run(gen, boat, 13.0)
    assert gen.lock == LOCKED
    gen.stop()
    ref, st = gen.step(boat.nav(), 13.0, DT)
    assert ref is None and st.mode == 'IDLE' and st.lock == UNLOCKED


def test_turning_state_is_only_reached_from_a_lock():
    """Corners on unlocked legs slew the heading too, but the state stays UNLOCKED."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.follow([(5, 0), (5, 5)], start=(0, 0), speed=0.8)
    log = run(gen, boat, 20.0)
    assert TURNING not in lock_states(log)
    assert all(r.heading_mode == HEADING_HOLD for _, r, _ in log if r is not None)


# ---------------------------------------------------------------------------- hold margin (T-412)

def _offset(profile):
    """Disturbance that puts the ideal boat profile(t) metres east of the hold point (0, 0)."""
    def d(b, t):
        b.x, b.y = profile(t), 0.0
    return d


def test_push_out_of_the_margin_and_back_gives_both_events_and_stats():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)                                  # default margin 1.0 m

    def prof(t):                                             # 0 -> 2 m in 1 s, back to 0 over 4 s
        if t < 5:
            return 0.0
        if t < 6:
            return 2.0 * (t - 5)
        return max(0.0, 2.0 - 0.5 * (t - 6))
    log = run(gen, boat, 20.0, disturb=_offset(prof))
    kinds_ = [k for _, k, _ in events(log) if k.startswith('hold.')]
    assert kinds_ == ['hold.left_margin', 'hold.recovered']
    t_out = events(log, 'hold.left_margin')[0][0]
    t_in = events(log, 'hold.recovered')[0][0]
    assert 5.0 < t_out < 6.5 and t_in > 8.0
    st = log[-1][2]
    assert st.inside_margin and not st.overpowered and st.excursions == 1
    assert 1.3 < st.max_excursion < 2.0                       # low-passed: below the 2 m raw peak
    assert st.time_outside == pytest.approx(t_in - t_out, abs=0.05)
    assert any(not s.inside_margin for t, _, s in log if t_out < t < t_in)


def test_wave_orbit_inside_the_margin_is_not_an_excursion():
    """A hull riding 0.6 m (amplitude) orbits at 1.6 s is not being pushed out of a 0.5 m margin."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0, margin=0.5)
    log = run(gen, boat, 30.0, disturb=_offset(lambda t: 0.6 * math.sin(2 * math.pi * t / 1.6)))
    assert not events(log, 'hold.left_margin')
    assert log[-1][2].margin == 0.5 and log[-1][2].excursions == 0


def test_a_push_stronger_than_the_thrust_is_reported_as_overpowered():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def prof(t):                                             # drifts away at 0.1 m/s from 2 s to 30 s,
        if t < 2:                                            # then comes back at 0.3 m/s
            return 0.0
        if t < 30:
            return 0.1 * (t - 2)
        return max(0.0, 2.8 - 0.3 * (t - 30))
    log = run(gen, boat, 45.0, disturb=_offset(prof))
    kinds_ = [k for _, k, _ in events(log) if k.startswith('hold.')]
    assert kinds_ == ['hold.left_margin', 'hold.overpowered', 'hold.regaining', 'hold.recovered']
    t_out = events(log, 'hold.left_margin')[0][0]
    t_over = events(log, 'hold.overpowered')[0][0]
    assert t_over == pytest.approx(t_out + gen.c.overpowered_s, abs=0.1)
    assert any(s.overpowered for _, _, s in log)
    assert not log[-1][2].overpowered


def test_a_slow_but_steady_recovery_is_not_overpowered():
    """Back from 3 m at 0.05 m/s (0.5 m per 10 s): slow, but closing in, so never 'overpowered'."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)
    log = run(gen, boat, 70.0, disturb=_offset(lambda t: 3.0 if t < 3 else max(0.0, 3.0 - 0.05 * (t - 3))))
    assert not events(log, 'hold.overpowered')
    assert events(log, 'hold.recovered')


def test_a_very_big_push_is_not_overpowered_while_it_comes_back():
    """Pushed 8 m away over 4 s, then back at 0.6 m/s: more than 10 s outside, closing all the time."""
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def prof(t):
        if t < 2:
            return 0.0
        if t < 6:
            return 2.0 * (t - 2)
        return max(0.0, 8.0 - 0.6 * (t - 6))
    log = run(gen, boat, 30.0, disturb=_offset(prof))
    assert not events(log, 'hold.overpowered')
    rec = events(log, 'hold.recovered')
    assert rec and 'farthest 7.' in rec[0][2]


def test_margin_only_applies_to_a_position_hold():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0, hold_position=False)
    log = run(gen, boat, 10.0, disturb=_offset(lambda t: 0.5 * t))   # drifts 5 m: allowed
    assert not [k for _, k, _ in events(log) if k.startswith('hold.')]
    assert log[-1][2].inside_margin


def test_position_only_hold_has_a_margin_too():
    gen, boat = ReferenceGenerator(), IdealBoat()
    gen.hold(0.0, 0.0, 0.0, hold_heading=False, margin=0.4)
    log = run(gen, boat, 10.0, disturb=_offset(lambda t: 0.0 if t < 3 else 0.8))
    assert events(log, 'hold.left_margin')


def test_pushed_beyond_the_return_limit_holds_where_the_push_ended():
    gen, boat = ReferenceGenerator(GuidanceConfig(hold_return_limit=5.0)), IdealBoat()
    gen.hold(0.0, 0.0, 0.0)

    def prof(t):                                             # carried 8 m, drifts back 1 m, stops there
        if t < 2:
            return 0.0
        if t < 10:
            return t - 2
        return max(7.0, 8.0 - 0.5 * (t - 10))
    log = run(gen, boat, 20.0, disturb=_offset(prof))
    re = events(log, 'hold.reanchored')
    assert len(re) == 1 and 14.5 < re[0][0] < 16.5   # 1 s after the low-passed peak, then 4 s braking
    t_re = re[0][0]
    after = [r for t, r, _ in log if t > t_re + 0.1]
    assert after and all(r.x == pytest.approx(after[0].x) for r in after)   # one new anchor
    assert 6.5 < after[0].x <= 8.0
    assert log[-1][2].inside_margin and log[-1][2].excursions == 1


def test_hold_reference_carries_the_return_speed_limit():
    gen = ReferenceGenerator()
    gen.hold(0.0, 0.0, 0.0)
    ref, _ = gen.step(Nav(3.0, 0.0, 0.0), 0.0, DT)
    assert ref.max_speed == pytest.approx(gen.c.hold_return_speed)
