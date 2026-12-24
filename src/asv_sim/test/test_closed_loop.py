"""Closed loop without ROS: hull model + waves + guidance core + DP controller (asv_sim.core.closed_loop).

What these prove: signs, wiring and the logic of hold and heading lock against a plausible boat.
What they cannot prove: gains. Every hull number is a GUESS until T-401 (PLAN.md feature 4), so the
thresholds are the README targets (0.3 m, 3 deg RMS) with the model's own margin, not tuning claims.
"""
import math

import numpy as np
import pytest

from asv_sim.core.boat_model import Boat, Hull, Sea, mixer, omnix_geometry
from asv_sim.core.closed_loop import hold_here, lf, simulate, square

LOCKED, TURNING = 1, 2


def rms(a):
    return float(np.sqrt(np.mean(np.asarray(a) ** 2)))


def kinds(run, prefix='heading_lock.'):
    return [k.split('.', 1)[1] for _, k, _ in run.events if k.startswith(prefix)]


# ---------------------------------------------------------------------------- the model itself

def test_each_command_axis_moves_the_hull_the_right_way():
    """Through the firmware's OmniX table and our sign conversion (PLAN.md conflicts 1-3)."""
    B = omnix_geometry(Hull())
    f = B @ mixer(1, 0, 0)
    assert f[0] > 0 and abs(f[1]) < 1e-9 and abs(f[2]) < 1e-9    # surge +: forward only
    f = B @ mixer(0, 1, 0)
    assert f[1] > 0 and abs(f[0]) < 1e-9 and abs(f[2]) < 1e-9    # sway +: left only (REP-103)
    f = B @ mixer(0, 0, 1)
    assert f[2] > 0 and abs(f[0]) < 1e-9 and abs(f[1]) < 1e-9    # yaw +: counter-clockwise only


def test_free_drift_follows_the_current():
    boat = Boat(sea=Sea(hs=0.0, wind_force=0.0, gust_sigma=0.0, yaw_moment=0.0, current=(0.2, 0.0)))
    for _ in range(3000):
        boat.step(0.01)
    assert boat.p[0] == pytest.approx(0.2 * 30, rel=0.15)


# ---------------------------------------------------------------------------- holds

def test_hold_in_waves_meets_the_targets_and_locks():
    r = simulate(hold_here(), 60, sea=Sea(hs=0.3, seed=3), seed=4)
    m = r.t > 10
    assert rms(r.xt[m]) < 0.3                                     # position error, m
    assert math.degrees(rms(lf(r.heading_err(), 0.02)[m])) < 3.0   # mean heading, deg
    assert 'locked' in kinds(r)
    t_lock = next(t for t, k, _ in r.events if k == 'heading_lock.locked')
    assert 10.0 <= t_lock <= 20.0
    assert not r.sat[m].any()                                     # the allocator keeps the mixer linear


def test_hold_recovers_from_a_40_newton_push():
    r = simulate(hold_here(), 50, sea=Sea(hs=0.2, seed=5), seed=6, pushes=[(20.0, 40.0, 0.0, 0.0)])
    before = r.xt[(r.t > 15) & (r.t < 20)]
    peak = r.xt[(r.t > 20) & (r.t < 26)].max()
    after = r.xt[(r.t > 35)]
    assert peak > before.max() + 0.1                              # the push did move the boat
    assert peak < 1.5                                             # but not far
    assert rms(after) < 0.3                                       # and it came back


def test_a_yaw_push_breaks_the_hold_lock_and_it_relocks():
    r = simulate(hold_here(), 60, sea=Sea(hs=0.2, seed=8), seed=9, pushes=[(20.0, 0.0, 0.0, 40.0)])
    seq = kinds(r)
    assert seq[:3] == ['locked', 'unlocked', 'locked'], seq
    unl = next((t, m) for t, k, m in r.events if k == 'heading_lock.unlocked')
    assert unl[0] >= 20.0 and 'pushed' in unl[1]


def test_hold_without_lock_never_locks():
    r = simulate(hold_here(heading_lock=False), 30, sea=Sea(hs=0.2))
    assert not kinds(r)
    assert not (r.lock == LOCKED).any()


def test_heading_only_hold_drifts_with_the_current_and_keeps_the_bow():
    # current only (no waves, wind or gusts, whose drift forces would mask it); the yaw moment
    # gives the heading loop work to do
    sea = Sea(hs=0.0, current=(0.15, 0.0), wind_force=0.0, gust_sigma=0.0, yaw_moment=1.0, seed=10)
    r = simulate(hold_here(hold_position=False), 40, sea=sea, start=(0.0, 0.0, math.radians(60)))
    assert r.x[-1] == pytest.approx(0.15 * 40, rel=0.25)          # carried downstream like a free hull
    assert abs(r.y[-1]) < 0.5
    assert math.degrees(rms(lf(r.heading_err(), 0.02)[r.t > 5])) < 3.0
    assert 'locked' in kinds(r)


def test_position_only_hold_keeps_position_and_lets_the_bow_go():
    sea = Sea(hs=0.2, yaw_moment=1.5, seed=12)
    r = simulate(hold_here(hold_heading=False), 40, sea=sea)
    assert rms(r.xt[r.t > 10]) < 0.3
    assert abs(r.psi[-1] - r.psi[0]) > math.radians(10)          # the yaw moment turned the bow
    assert not kinds(r)


def test_a_position_jump_in_odometry_moves_the_boat_gently():
    """D-007 keeps GNSS jumps out of odom; if one got through anyway (0.6 m), the boat follows it
    at the capped pull-back speed, without saturating, and settles."""
    jump = lambda t: (0.6, 0.0, 0.0) if t >= 20.0 else (0.0, 0.0, 0.0)   # noqa: E731
    r = simulate(hold_here(), 45, sea=Sea(hs=0.2, seed=13), seed=14, odom_error=jump)
    i = int(np.searchsorted(r.t, 20.0))
    # 2 s average speed (the hull also rides the waves' orbital motion, ~1 m/s peaks at Hs 0.2 m)
    speed = np.hypot(np.diff(lf(r.x, 0.02)), np.diff(lf(r.y, 0.02))) / 0.02
    assert speed[i:i + 400].max() < 0.7                          # m/s: 0.4-0.5 over 7 seeds
    assert not r.sat[i:].any()
    assert rms(r.xt[r.t > 32]) < 0.3                             # settled on the shifted estimate
    assert np.mean(r.x[r.t > 35]) == pytest.approx(-0.6, abs=0.25)  # truth: hold point (0, 0) - 0.6 m


def test_a_heading_source_handover_ramp_keeps_the_lock():
    """The source selector (PLAN.md feature 1) removes a heading offset at <= 1 deg/s. A 5 deg
    ramp over 5 s during a locked hold must not break the lock (break at 12 deg for 1 s)."""
    def ramp(t):
        return (0.0, 0.0, math.radians(min(max(t - 20.0, 0.0), 5.0)))
    r = simulate(hold_here(), 40, sea=Sea(hs=0.3, yaw_moment=3.0, seed=15), seed=16, odom_error=ramp)
    assert kinds(r) == ['locked']                                # locked at 10 s, never broken
    assert rms(r.xt[r.t > 10]) < 0.3


# ---------------------------------------------------------------------------- hold margin (T-412)

def test_a_big_shove_leaves_the_margin_and_the_boat_comes_back():
    """150 N for 2 s (a hard hand shove or a wake) pushes the boat ~3.4 m: out of the 1 m margin,
    back inside within ~5 s, never 'overpowered', heading kept."""
    r = simulate(hold_here(), 60, sea=Sea(hs=0.3, yaw_moment=3.0, seed=2), seed=3, pushes=[(20.0, 150.0, 0.0, 0.0)])
    hold = [(t, k) for t, k, _ in r.events if k.startswith('hold.')]
    assert [k for _, k in hold] == ['hold.left_margin', 'hold.recovered']
    t_out, t_in = hold[0][0], hold[1][0]
    assert 20.0 < t_out < 21.5
    assert t_in - t_out < 12.0
    msg = next(m for _, k, m in r.events if k == 'hold.recovered')
    assert 2.4 < float(msg.split('farthest ')[1].split(' m')[0]) < 3.6   # low-passed peak (raw ~3.4 m)
    assert math.degrees(np.max(np.abs(lf(r.heading_err(), 0.02)[r.t > 15]))) < 5.0
    assert rms(r.xt[r.t > 40]) < 0.3                             # settled again


def test_a_push_stronger_than_the_thrust_is_reported_and_the_boat_is_not_driven_back_blind():
    """200 N for 25 s against reverse surge (~113 N of thrust, GUESS) carries the boat ~50 m:
    'overpowered' 10 s after leaving the margin, while the push still acts; when the push ends
    the way back is beyond the 10 m return limit, so it holds where it is ('reanchored')."""
    r = simulate(hold_here(), 70, sea=Sea(hs=0.2, seed=4), seed=5, pushes=[(10.0, 200.0, 0.0, 0.0, 25.0)])
    seq = [k for _, k, _ in r.events if k.startswith('hold.')]
    assert seq == ['hold.left_margin', 'hold.overpowered', 'hold.regaining', 'hold.reanchored'], seq
    t_over = next(t for t, k, _ in r.events if k == 'hold.overpowered')
    t_re = next(t for t, k, _ in r.events if k == 'hold.reanchored')
    assert t_over < 35.0 < t_re < 43.0                           # reported during the push; anchor after it
    assert r.sat[(r.t > 15) & (r.t < 34)].mean() > 0.5           # thrust at its limit meanwhile
    i = int(np.searchsorted(r.t, t_re))
    late = r.t > t_re + 10
    drift = np.hypot(np.mean(r.x[late]) - r.x[i], np.mean(r.y[late]) - r.y[i])
    assert drift < 1.0                                           # stayed at the new anchor
    assert np.hypot(np.mean(r.x[late]), np.mean(r.y[late])) > 20.0   # did not cross back to the old one


def test_with_no_return_limit_the_boat_comes_all_the_way_back_at_the_return_speed():
    from asv_guidance.core.reference import GuidanceConfig
    r = simulate(hold_here(), 120, sea=Sea(hs=0.2, seed=4), seed=5, pushes=[(10.0, 200.0, 0.0, 0.0, 25.0)],
                 gd_cfg=GuidanceConfig(hold_return_limit=0.0))
    seq = [k for _, k, _ in r.events if k.startswith('hold.')]
    assert seq == ['hold.left_margin', 'hold.overpowered', 'hold.regaining', 'hold.recovered'], seq
    d = lf(np.hypot(r.x, r.y), 0.02)
    v = -np.diff(d) / 0.02
    m = (r.t[1:] > 45) & (r.t[1:] < 80)
    assert 0.6 < v[m].mean() < 0.85                              # hold_return_speed 0.8 m/s


# ---------------------------------------------------------------------------- paths

@pytest.mark.parametrize('hull', [Hull(), Hull(d_lin=(12, 30, 4.5), d_quad=(30, 90, 4.5)), Hull(f_fwd=38.0, f_rev=30.0)],
                         ids=['nominal', 'drag x1.5', 'thrust -25%'])
def test_transit_speed_is_the_commanded_speed(hull):
    """E-033: the observer and the wave filter used linear drag only while the feed-forward used
    linear + quadratic, so the boat ran 20-30 % fast (0.8 -> 0.97 m/s). One drag model everywhere,
    and the observer absorbs whatever the model gets wrong (here the hull differs on purpose)."""
    for speed in (0.8, 1.2):
        def goal(gen, boat):
            gen.follow([(80.0, 0.0)], start=tuple(boat.p), speed=speed)
        r = simulate(goal, 80, sea=Sea(hs=0.2, seed=1), seed=2, hull=hull)
        m = (r.x[1:] > 15) & (r.x[1:] < 60)
        v = (np.diff(r.x) / 0.02)[m].mean()
        assert v == pytest.approx(speed, rel=0.05), (speed, v)



def test_square_locks_every_long_leg_and_turns_before_each_corner():
    # 20 m legs: 25 s each, so a lock is certain once the turn has settled. A 15 m leg is marginal
    # with a stronger yaw moment (the ROS sim's 3 N m): settling eats the margin over 10 s.
    r = simulate(square(20, 0.8), 130, sea=Sea(hs=0.3, yaw_moment=3.0, seed=2), seed=3)
    assert r.done_t == r.done_t, 'did not finish'
    assert kinds(r) == ['locked', 'turning', 'unlocked'] * 3 + ['locked', 'unlocked']
    # each turn starts while the boat is still on the leg before the corner
    for t, k, _ in r.events:
        if k == 'heading_lock.turning':
            i = int(np.searchsorted(r.t, t))
            assert r.seg[i] == r.seg[i - 1]
    m = (r.t > 3) & (r.t < r.done_t)
    assert rms(r.xt[m]) < 0.3                                     # cross-track, m
    assert (r.lock[m] == LOCKED).mean() > 0.4                     # locked for most of the straights


def test_lock_steadies_the_heading_when_the_planner_replans():
    """The reason for the lock (study Table 1): a planner re-plans every 0.5 s with the goal
    jittering 0.3 m sideways; locked, the heading reference stays put instead of chasing it."""
    def transit(lock, seed=1):
        rng = np.random.default_rng(seed)
        nxt = {'t': 0.5}

        def goal(gen, boat):
            gen.follow([(60.0, 0.0)], start=tuple(boat.p), speed=0.8, heading_lock=lock)

        def replan(gen, boat, t):
            if t >= nxt['t'] and gen.mode == 'FOLLOW':
                nxt['t'] += 0.5
                gen.follow([(60.0, 0.3 * rng.standard_normal())], start=tuple(boat.p), speed=0.8,
                           heading_lock=lock, keep_lock=True)
        return simulate(goal, 80, sea=Sea(hs=0.3, yaw_moment=3.0, seed=seed), replan=replan)

    on, off = transit(True), transit(False)

    def travel(r):
        m = (r.t > 15) & (r.t < (r.done_t if r.done_t == r.done_t else 1e9) - 5)
        return float(np.sum(np.abs(np.diff(np.unwrap(r.psi_ref[m])))))

    def yaw_rate(r):
        m = (r.t > 15) & (r.t < (r.done_t if r.done_t == r.done_t else 1e9) - 5)
        return rms(np.diff(np.unwrap(r.psi[m])) / 0.02)
    assert travel(on) < 0.5 * travel(off)
    assert yaw_rate(on) < 0.9 * yaw_rate(off)
    assert 'locked' in kinds(on)
