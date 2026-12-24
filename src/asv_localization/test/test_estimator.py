"""The one solution: accurate in waves, and never kicked by a change of source. No ROS."""
import math
import random

import pytest
from asv_common.angles import wrap_pi
from asv_localization.core.estimator import Estimator, EstimatorConfig, GyroCheck


class World:
    """A boat circling in chop; samples as the sensors give them, with their delays."""

    def __init__(self, seed=1, pos_noise=0.0, vel_bias=0.0, vel_noise=0.03):
        self.rng, self.pn, self.vn = random.Random(seed), pos_noise, vel_noise
        self.vel_bias = vel_bias

    def truth(self, t):
        w = 2 * math.pi / 3.0
        x = 0.4 * t + 0.25 * math.sin(w * t)
        y = 5 * math.sin(0.05 * t) + 0.2 * math.cos(w * t)
        vx, vy = 0.4 + 0.25 * w * math.cos(w * t), 0.25 * math.cos(0.05 * t) - 0.2 * w * math.sin(w * t)
        ax, ay = -0.25 * w * w * math.sin(w * t), -0.0125 * math.sin(0.05 * t) - 0.2 * w * w * math.cos(w * t)
        yaw, r = 0.1 * t + 0.1 * math.sin(2 * t), 0.1 + 0.2 * math.cos(2 * t)
        return x, y, vx, vy, ax, ay, wrap_pi(yaw), r


def drive(est, w, t0, t1, pos='a', hdg='a', d=None, imu=True, offsets=None, yaw_off=None, delay=0.12, watch=None):
    """200 Hz IMU, 5 Hz position + velocity, 50 Hz heading. Sources a and b differ by `offsets`/`yaw_off`."""
    offsets, yaw_off = offsets or {}, yaw_off or {}
    n0, n1 = round(t0 * 200), round(t1 * 200)
    for k in range(n0, n1):
        t = k / 200
        x, y, vx, vy, ax, ay, yaw, r = w.truth(t)
        if imu:
            c, s = math.cos(yaw), math.sin(yaw)
            est.imu(t, r + w.rng.gauss(0, 0.002), c * ax + s * ay + w.rng.gauss(0, 0.03), -s * ax + c * ay)
        if hdg and k % 4 == 0:
            est.heading(t, wrap_pi(yaw + yaw_off.get(hdg, 0.0)), hdg)
        if pos and k % 40 == 0 and t > delay:
            m = t - delay
            X = w.truth(m)
            o = offsets.get(pos, (0, 0))
            est.position(m, X[0] + o[0] + w.rng.gauss(0, w.pn), X[1] + o[1] + w.rng.gauss(0, w.pn), 1.5, pos)
            est.velocity(m, X[2] + w.vel_bias + w.rng.gauss(0, w.vn), X[3] + w.rng.gauss(0, w.vn), 0.1)
        est.tick(t)
        if watch is not None:
            watch.append((t, est.solution(), (x, y, vx, vy, yaw)))


def steps(watch):
    """Largest jump between samples beyond what the velocity explains, and in heading [m, deg]."""
    dp = dh = 0.0
    for (t0, a, _), (t1, b, _) in zip(watch, watch[1:]):
        if a and b:
            dt = t1 - t0
            dp = max(dp, math.hypot(b.x - a.x - a.vx * dt, b.y - a.y - a.vy * dt))
            dh = max(dh, abs(math.degrees(wrap_pi(b.yaw - a.yaw - a.yaw_rate * dt))))
    return dp, dh


def test_follows_a_boat_in_waves_better_than_the_receiver():
    est, w, seen = Estimator(), World(pos_noise=0.4), []
    drive(est, w, 0, 90, watch=seen)
    tail = [(s, x) for t, s, x in seen if t > 30]
    rms = math.sqrt(sum((s.x - x[0]) ** 2 + (s.y - x[1]) ** 2 for s, x in tail) / len(tail))
    rms_v = math.sqrt(sum((s.vx - x[2]) ** 2 + (s.vy - x[3]) ** 2 for s, x in tail) / len(tail))
    yaw = max(abs(math.degrees(wrap_pi(s.yaw - x[4]))) for s, x in tail)
    print(f'position {rms:.3f} m RMS (receiver {0.4 * math.sqrt(2):.2f}), velocity {rms_v:.3f} m/s, heading {yaw:.2f} deg')
    assert rms < 0.25 and rms_v < 0.06 and yaw < 1.0


def test_a_biased_speed_does_not_become_a_lasting_offset():
    est, w, seen = Estimator(), World(vel_bias=0.05), []
    drive(est, w, 0, 90, watch=seen)
    assert abs(sum(s.x - x[0] for t, s, x in seen if t > 60) / (30 * 200)) < 0.35


def test_changing_source_does_not_move_the_boat():
    est, w, seen = Estimator(), World(), []
    off, yoff = {'b': (2.0, -1.0)}, {'b': math.radians(8)}
    drive(est, w, 0, 30, 'a', 'a', offsets=off, yaw_off=yoff)
    drive(est, w, 30, 60, 'b', 'b', offsets=off, yaw_off=yoff, watch=seen)
    dp, dh = steps(seen)
    print(f'largest step {dp * 100:.1f} cm, {dh:.2f} deg')
    assert dp < 0.05 and dh < 0.3                              # the sources are 2.2 m and 8 deg apart
    t, s, x = seen[-1]                                         # and it has walked over to the new one
    assert s.x - x[0] == pytest.approx(2.0, abs=0.1) and s.y - x[1] == pytest.approx(-1.0, abs=0.1)
    assert math.degrees(wrap_pi(s.yaw - x[4])) == pytest.approx(8.0, abs=0.3)


def test_a_jump_inside_one_source_is_walked_to():
    est, w, seen = Estimator(), World(), []
    drive(est, w, 0, 20)
    drive(est, w, 20, 25, offsets={'a': (6.0, 0.0)}, yaw_off={'a': math.radians(-20)}, watch=seen)
    dp, dh = steps(seen)
    assert est.jumps == 2 and dp < 0.05 and dh < 0.3             # jumps of 6 m and 20 deg
    assert seen[-1][1].x - seen[-1][2][0] == pytest.approx(0.5, abs=0.5)       # 5 s at 0.2 m/s, minus the filter's lag
    assert math.degrees(wrap_pi(seen[-1][1].yaw - seen[-1][2][4])) == pytest.approx(-4.5, abs=0.3)


def test_coasts_on_the_imu_then_says_lost_and_starts_afresh():
    est, w, seen = Estimator(), World(), []
    drive(est, w, 0, 20)
    drive(est, w, 20, 24, pos=None, hdg=None, watch=seen)
    t_lost = next(t for t, s, _ in seen if s is None)
    assert 1.65 < t_lost - 20 < 2.05                            # position_coast_s after the last fix's epoch
    s, x = [(s, x) for t, s, x in seen if s][-1]
    assert math.hypot(s.x - x[0], s.y - x[1]) < 0.3 and est.has_heading      # the gyro carries on longer
    drive(est, w, 24, 26, offsets={'a': (30.0, 0.0)}, watch=seen)
    assert seen[-1][1].x - seen[-1][2][0] == pytest.approx(30.0, abs=0.3)     # nobody was using it: no slow walk


def test_without_the_imu_the_other_receiver_still_gives_a_solution():
    est, w, seen = Estimator(), World(), []
    drive(est, w, 0, 20)
    drive(est, w, 20, 30, 'b', 'b', imu=False, watch=seen)
    assert all(s for _, s, _ in seen)
    assert max(math.hypot(s.x - x[0], s.y - x[1]) for _, s, x in seen) < 0.8
    assert max(abs(math.degrees(wrap_pi(s.yaw - x[4]))) for t, s, x in seen if t > 22) < 5


def test_the_whole_vn200_dying_does_not_jump_to_the_other_receiver():
    """IMU, position and heading stop together; the selector needs its 1 s timeout before the UM982, 8 m
    away, takes over. Found by sim_sources.py: the solution used to jump the full 8 m."""
    est, w, seen = Estimator(), World(), []
    off = {'b': (8.0, 0.0)}
    drive(est, w, 0, 20, offsets=off)
    drive(est, w, 20, 21.2, None, None, imu=False, watch=seen)
    drive(est, w, 21.2, 30, 'b', 'b', imu=False, offsets=off, yaw_off={'b': 0.2}, watch=seen)
    assert all(s for _, s, _ in seen)
    dp, dh = steps(seen)
    print(f'largest step {dp * 100:.1f} cm, {dh:.2f} deg')
    assert dp < 0.15 and dh < 2.0                              # blind: no accelerometer, no gyro


def test_heading_crosses_the_wrap_and_late_samples_are_harmless():
    est = Estimator()
    for k in range(4000):
        t, yaw = k / 200, wrap_pi(3.0 + 0.5 * k / 200)
        est.imu(t, 0.5, 0, 0)
        if k % 20 == 0 and k > 40:
            est.heading(t - 0.15, wrap_pi(yaw - 0.075), 'um982')
            est.heading(t - 0.5, 0.0, 'um982')                 # out of order: ignored
    assert abs(math.degrees(wrap_pi(est.yaw - yaw))) < 0.5 and est.jumps == 0


def test_a_clock_step_restarts_instead_of_integrating_it():
    est = Estimator()
    est.imu(10.0, 0, 0, 0)
    est.position(10.0, 0, 0, 1, 'a')
    est.heading(10.0, 0, 'a')
    est.vx = 5.0
    est.imu(5000.0, 0, 0, 0)
    est.tick(5000.0)
    assert est.solution() is None and abs(est.x) < 1.0


def test_gyro_check():
    g = GyroCheck(2.0)
    assert max(g.add(k * 0.02, wrap_pi(0.3 * k * 0.02 + 3), 0.3 * k * 0.02) for k in range(1000)) < 1e-6
    assert g.add(20.0, wrap_pi(6.0 + 3 + math.radians(15)), 6.0) == pytest.approx(15, abs=0.1)
    assert EstimatorConfig().heading_jump_deg < 15
