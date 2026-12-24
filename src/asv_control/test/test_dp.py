"""DP controller core: allocator, wave filter, observer, heading loop (no ROS)."""
import math

import numpy as np
import pytest

from asv_control.core.dp import (FILTER_STIFF, HEADING_LOCKED, Allocator, Config, DPController, Ref, State,
                                 WaveFilter)


def test_allocator_never_saturates_the_mixer_and_keeps_heading_first():
    a = Allocator(Config())
    for tau in ([500, 0, 0], [0, -500, 0], [400, 400, 60], [-300, 200, -200], [10, 5, 2]):
        inp, sat = a.to_inputs(np.array(tau, float))
        assert abs(inp[0]) + abs(inp[1]) + abs(inp[2]) <= 1.0 + 1e-9
    inp, sat = a.to_inputs(np.array([400.0, 400.0, 30.0]))
    assert sat and inp[2] == pytest.approx(30.0 / 77.0)          # heading got all it asked for
    assert inp[0] / inp[1] == pytest.approx((400 / 144) / (400 / 129))   # translation direction kept
    inp, sat = a.to_inputs(np.array([10.0, 0.0, 0.0]))
    assert not sat and inp[0] == pytest.approx(10.0 / 144.0)
    inp, _ = a.to_inputs(np.array([-10.0, 0.0, 0.0]))
    assert inp[0] == pytest.approx(-10.0 / 113.0)                # reverse thrust is weaker


def test_allocator_slew_limits_each_input():
    a = Allocator(Config(slew_per_s=4.0))
    out, _ = a.step(np.array([500.0, 0, 0]), 0.02)
    assert out[0] == pytest.approx(0.08)                         # 4 /s x 0.02 s


def test_wave_filter_passes_the_slow_motion_and_rejects_the_waves():
    c = Config()
    wf = WaveFilter(c.wave_w0, c.wf_sig_lf)
    dt, errs = 0.02, []
    for k in range(int(60 / dt)):
        t = k * dt
        slow = 0.02 * t                                         # 2 cm/s drift
        wave = 0.08 * math.sin(c.wave_w0 * t)                    # 8 cm wave motion
        p = np.array([slow + wave, 0.0])
        v = np.array([0.02 + 0.08 * c.wave_w0 * math.cos(c.wave_w0 * t), 0.0])
        pl, vl = wf.step(p, v, np.zeros(2), dt)
        if t > 20:
            errs.append(pl[0] - slow)
    assert np.sqrt(np.mean(np.square(errs))) < 0.03              # < 3 cm of the 8 cm wave gets through


def _settle(ctl, ref, steps, force=None):
    """Point mass with the controller's own model: check the loops are wired with the right signs."""
    c = ctl.c
    M = c.M
    x = np.zeros(2)
    psi, nu = 0.0, np.zeros(3)
    for _ in range(steps):
        R = np.array([[math.cos(psi), -math.sin(psi)], [math.sin(psi), math.cos(psi)]])
        nud_prev = getattr(ctl, '_test_nud', np.zeros(3))
        out = ctl.step(State(x[0], x[1], psi, nu[0], nu[1], nu[2]), nud_prev[:2], ref, 0.02)
        tau = ctl.alloc.to_wrench(np.array([out.surge, out.sway, out.yaw]))
        ext = np.zeros(3) if force is None else np.r_[R.T @ np.array(force[:2]), force[2]]
        nud = (tau + ext - np.array(c.d_lin) * nu) / M
        ctl._test_nud = nud                                     # the accelerometer of this toy plant
        nu = nu + nud * 0.02
        x = x + R @ nu[:2] * 0.02
        psi += nu[2] * 0.02
    return x, psi, out


def test_loops_drive_the_boat_to_the_reference():
    ctl = DPController(Config())
    x, psi, out = _settle(ctl, Ref(1.0, -0.5, 0.3, wave_filter=FILTER_STIFF), 1500)
    assert np.allclose(x, [1.0, -0.5], atol=0.05) and abs(psi - 0.3) < math.radians(1)


def test_observer_removes_a_steady_push_and_a_steady_yaw_moment():
    for mode in (0, HEADING_LOCKED):
        ctl = DPController(Config())
        x, psi, out = _settle(ctl, Ref(0.0, 0.0, 0.0, heading_mode=mode, wave_filter=FILTER_STIFF), 3000,
                              force=(15.0, -10.0, 3.0))
        assert np.hypot(*x) < 0.05 and abs(psi) < math.radians(1), (mode, x, psi)


def test_pull_back_is_capped_after_a_big_offset():
    ctl = DPController(Config())
    out = ctl.step(State(10.0, 0.0, 0.0, 0.0, 0.0, 0.0), np.zeros(2), Ref(0.0, 0.0, 0.0, wave_filter=FILTER_STIFF), 0.02)
    # 10 m away: velocity command limited by e_pos_max (1.5 m x 0.7/s = 1.05 m/s), not 7 m/s
    assert out.position_error == pytest.approx(10.0)
    ctl2 = DPController(Config())
    out2 = ctl2.step(State(1.5, 0.0, 0.0, 0.0, 0.0, 0.0), np.zeros(2), Ref(0.0, 0.0, 0.0, wave_filter=FILTER_STIFF), 0.02)
    assert out.wrench[0] == pytest.approx(out2.wrench[0], rel=1e-6)


def test_level_accel_removes_gravity_from_a_tilted_imu():
    rclpy = pytest.importorskip('rclpy')  # noqa: F841  (the node module imports ROS messages)
    from types import SimpleNamespace as N
    from asv_control.ros.dp_controller_node import level_accel
    roll = math.radians(10)
    # boat at rest, rolled 10 deg, heading 30 deg: specific force = gravity seen in the body frame
    yaw = math.radians(30)
    cr, sr, cy, sy = math.cos(roll / 2), math.sin(roll / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    # quaternion for yaw then roll (ZYX with pitch 0)
    q = N(w=cy * cr, x=cy * sr, y=sy * sr, z=sy * cr)
    g_body = np.array([0.0, 9.81 * math.sin(roll), 9.81 * math.cos(roll)])
    m = N(orientation=q, linear_acceleration=N(x=g_body[0], y=g_body[1], z=g_body[2]))
    a = level_accel(m)
    assert np.allclose(a, [0.0, 0.0], atol=1e-6)
