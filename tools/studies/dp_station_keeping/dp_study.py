#!/usr/bin/env python3
"""dp_study.py - station keeping / path holding study for a 4xT200 OmniX boat in waves.

Compares what the controller relies on:
  gps_pid      PID on raw GNSS coordinates (derivative from differenced positions)
  gps_doppler  PID on raw GNSS coordinates, damping from GNSS Doppler velocity
  fused        IMU + Doppler + GNSS (with a GNSS-bias state) Kalman filter,
               cascade position->velocity control + disturbance observer, NO wave filter
  full         fused + wave filter (controller acts on low-frequency motion only)
  landmark     full, but position measured relative to a fixed landmark by LiDAR

Everything is an ILLUSTRATIVE model: hull mass, added mass and drag are guesses
until system identification; sensor noise follows the UM982 / VN-200 datasheets;
the GNSS position error is ASSUMED to wander (Gauss-Markov, 0.8 m, 5 min) - log a
static UM982 for 30 min and replace those two numbers with measured ones.

Scenarios: "hold" = 3 min station keeping, 40 N hand push for 2 s at t=60 s,
GNSS position jumps 0.6 m at t=120 s. "path" = 40 m line at 1 m/s, push at t=20 s.
CFG holds the gains; CFG["wf_sig_lf"] is the stiffness knob (wave-filter bandwidth).

Run:  python3 dp_study.py [out.npz] [Hs_m] [Tp_s]     (default 0.3 m, 1.6 s)
"""
import math
import sys

import numpy as np

DT = 0.01                      # 100 Hz simulation and control
G = 9.81

# ---------------------------------------------------------------- boat model (guesses)
M_RB = np.array([30.0, 30.0, 2.5])          # kg, kg, kg m^2
M_A = np.array([3.0, 15.0, 1.0])            # added mass
M = M_RB + M_A
D_LIN = np.array([8.0, 20.0, 3.0])
D_QUAD = np.array([20.0, 60.0, 3.0])

# 4 x T200, OmniX (vectored X): FL, FR, RL, RR
C45 = math.sqrt(0.5)
T_POS = np.array([[0.35, 0.25], [0.35, -0.25], [-0.35, 0.25], [-0.35, -0.25]])
T_DIR = np.array([[C45, -C45], [C45, C45], [C45, C45], [C45, -C45]])
B = np.zeros((3, 4))
B[0] = T_DIR[:, 0]
B[1] = T_DIR[:, 1]
B[2] = T_POS[:, 0] * T_DIR[:, 1] - T_POS[:, 1] * T_DIR[:, 0]
B_PINV = np.linalg.pinv(B)
F_FWD, F_REV = 51.0, -40.0                  # N per thruster at 16 V (T200, approx)
ACT_DELAY = 6                               # steps: RC override -> autopilot -> ESC (0.06 s)
ACT_TAU = 0.08                              # s: ESC + propeller spin-up


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(psi):
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


def allocate(tau):
    """Newtons/Nm -> 4 thruster forces. Heading keeps priority: when the demand does not
    fit, the translation is scaled down as a whole (direction kept)."""
    fy = B_PINV @ np.array([0.0, 0.0, tau[2]])
    ft = B_PINV @ np.array([tau[0], tau[1], 0.0])

    def max_scale(base, part):
        a = 1.0
        for b, p in zip(base, part):
            if p > 1e-9:
                a = min(a, (F_FWD - b) / p)
            elif p < -1e-9:
                a = min(a, (F_REV - b) / p)
        return max(0.0, a)

    beta = max_scale(np.zeros(4), fy)
    fy = fy * beta
    alpha = max_scale(fy, ft)
    return np.clip(fy + alpha * ft, F_REV, F_FWD)


# ---------------------------------------------------------------- environment
class Environment:
    """Waves (small body follows the water), current, wind, wave drift, gusts."""

    def __init__(self, rng, hs=0.30, tp=1.6, wave_from_deg=210.0):
        self.wp = 2 * math.pi / tp
        n = 40
        w = np.linspace(0.55 * self.wp, 2.6 * self.wp, n)
        dw = w[1] - w[0]
        s = (5.0 / 16.0) * hs ** 2 * self.wp ** 4 * w ** -5 * np.exp(-1.25 * (self.wp / w) ** 4)
        amp = np.sqrt(2 * s * dw)
        lam = 2 * math.pi * G / w ** 2                    # wavelength
        x = math.pi * 1.0 / lam                           # 1 m hull averages short waves
        amp = amp * np.clip(np.sin(x) / x, 0.0, 1.0)
        prop = math.radians(wave_from_deg + 180.0)        # direction of travel
        self.w, self.amp = w, amp
        self.dir = prop + rng.uniform(-math.radians(25), math.radians(25), n)
        self.phase = rng.uniform(0, 2 * math.pi, n)
        self.yaw_phase = rng.uniform(0, 2 * math.pi, n)
        self.prop = prop
        self.current = np.array([0.12, 0.08])
        self.wind_mean = 6.0 * np.array([math.cos(math.radians(60)), math.sin(math.radians(60))])
        self.gust = np.zeros(2)
        self.gust_n = 0.0
        self.rng = rng

    def step(self, t):
        arg = self.w * t + self.phase
        cd, sd = np.cos(self.dir), np.sin(self.dir)
        vel = self.amp * self.w * np.cos(arg)
        acc = -self.amp * self.w ** 2 * np.sin(arg)
        u_w = np.array([np.sum(vel * cd), np.sum(vel * sd)])
        a_w = np.array([np.sum(acc * cd), np.sum(acc * sd)])
        n_wave = 6.0 * np.sum(self.amp * np.sin(self.w * t + self.yaw_phase))
        # gusts: Ornstein-Uhlenbeck, sigma 3 N (force) / 0.4 Nm, tau 4 s
        k = DT / 4.0
        self.gust += -k * self.gust + 3.0 * math.sqrt(2 * k) * self.rng.standard_normal(2)
        self.gust_n += -k * self.gust_n + 0.4 * math.sqrt(2 * k) * self.rng.standard_normal()
        drift = (4.0 + 2.0 * math.sin(2 * math.pi * t / 40.0)) * np.array(
            [math.cos(self.prop), math.sin(self.prop)])
        f_world = self.wind_mean + self.gust + drift
        n_env = 0.5 + self.gust_n + n_wave
        return self.current + u_w, a_w, f_world, n_env


# ---------------------------------------------------------------- sensors
class Sensors:
    """UM982 (10 Hz position, Doppler velocity, dual-antenna heading), VN-200 IMU (100 Hz),
    optional LiDAR range to one fixed landmark (10 Hz)."""

    def __init__(self, rng, gnss_jump_t=None, gnss_jump=(0.6, 0.0)):
        self.rng = rng
        self.sig_b, self.tau_b = 0.8, 300.0               # GNSS position bias (Gauss-Markov)
        self.bias = rng.standard_normal(2) * self.sig_b
        self.jump_t = gnss_jump_t
        self.jump = np.array(gnss_jump)
        self.gyro_bias = math.radians(0.002) * rng.standard_normal()
        self.acc_bias = 0.01 * rng.standard_normal(2)

    def step_bias(self, t):
        k = DT / self.tau_b
        self.bias += -k * self.bias + self.sig_b * math.sqrt(2 * k) * self.rng.standard_normal(2)
        if self.jump_t is not None and abs(t - self.jump_t) < DT / 2:
            self.bias += self.jump

    def gnss(self, p, v_world, psi):
        r = self.rng
        return (p + self.bias + 0.15 * r.standard_normal(2),
                v_world + 0.03 * r.standard_normal(2),
                wrap(psi + math.radians(0.15) * r.standard_normal()))

    def imu(self, a_body, r_rate):
        r = self.rng
        return (a_body + self.acc_bias + 0.012 * r.standard_normal(2),
                r_rate + self.gyro_bias + math.radians(0.025) * r.standard_normal())

    def landmark(self, p, psi, lm):
        rel = rot(psi).T @ (lm - p)
        return rel + 0.03 * self.rng.standard_normal(2)


# ---------------------------------------------------------------- estimators
class HeadingFilter:
    def __init__(self):
        self.psi = None

    def predict(self, r):
        if self.psi is not None:
            self.psi = wrap(self.psi + r * DT)

    def update(self, z):
        self.psi = z if self.psi is None else wrap(self.psi + 0.2 * wrap(z - self.psi))


class NavKF:
    """Per axis: [p, v, b] (b = GNSS position bias, Gauss-Markov) driven by IMU accel.
    use_bias=False -> [p, v] with a position sensor that has no bias (landmark)."""

    def __init__(self, use_bias=True, sig_acc=0.06, sig_b=0.8, tau_b=300.0):
        n = 3 if use_bias else 2
        self.n = n
        self.x = None
        self.P = np.diag([4.0, 0.25, sig_b ** 2][:n])
        F = np.eye(n)
        F[0, 1] = DT
        if use_bias:
            F[2, 2] = 1 - DT / tau_b
        self.F = F
        self.Q = np.zeros((n, n))
        self.Q[1, 1] = sig_acc ** 2 * DT
        self.Q[0, 0] = 1e-6
        if use_bias:
            self.Q[2, 2] = 2 * sig_b ** 2 / tau_b * DT
        self.xs = [None, None]
        self.Ps = [self.P.copy(), self.P.copy()]

    def init(self, p, v):
        for i in range(2):
            x = np.zeros(self.n)
            x[0], x[1] = p[i], v[i]
            self.xs[i] = x

    def predict(self, a_world):
        for i in range(2):
            x = self.F @ self.xs[i]
            x[0] += 0.5 * a_world[i] * DT * DT
            x[1] += a_world[i] * DT
            self.xs[i] = x
            self.Ps[i] = self.F @ self.Ps[i] @ self.F.T + self.Q

    def _upd(self, i, H, z, r, gate=25.0):
        x, P = self.xs[i], self.Ps[i]
        y = z - H @ x
        S = H @ P @ H + r
        if y * y / S > gate:
            return False
        K = P @ H / S
        self.xs[i] = x + K * y
        self.Ps[i] = (np.eye(self.n) - np.outer(K, H)) @ P
        return True

    def update_pos(self, z, r=0.15 ** 2, with_bias=True):
        H = np.zeros(self.n)
        H[0] = 1.0
        if with_bias and self.n == 3:
            H[2] = 1.0
        for i in range(2):
            self._upd(i, H, z[i], r)

    def update_vel(self, z, r=0.03 ** 2):
        H = np.zeros(self.n)
        H[1] = 1.0
        for i in range(2):
            self._upd(i, H, z[i], r)

    @property
    def p(self):
        return np.array([self.xs[0][0], self.xs[1][0]])

    @property
    def v(self):
        return np.array([self.xs[0][1], self.xs[1][1]])


class WaveFilter:
    """Splits motion into low-frequency (LF) and wave-frequency parts, per axis:
    [pL, vL, pW, vW]; pW is a damped oscillator at the wave peak frequency w0."""

    def __init__(self, w0, zeta=0.3, sig_lf=0.25, sig_w=0.65):
        A = np.zeros((4, 4))
        A[0, 1] = 1
        A[2, 3] = 1
        A[3, 2] = -w0 ** 2
        A[3, 3] = -2 * zeta * w0
        self.F = np.eye(4) + A * DT + 0.5 * (A @ A) * DT * DT
        self.Q = np.diag([1e-7, sig_lf ** 2 * DT, 1e-7, sig_w ** 2 * DT])
        self.H = np.array([[1.0, 0, 1.0, 0], [0, 1.0, 0, 1.0]])
        self.R = np.diag([0.03 ** 2, 0.03 ** 2])
        self.xs = [np.zeros(4), np.zeros(4)]
        self.Ps = [np.diag([1.0, 0.1, 0.05, 0.1]) for _ in range(2)]
        self.started = False

    def step(self, p, v, a_lf_world):
        if not self.started:
            for i in range(2):
                self.xs[i] = np.array([p[i], v[i], 0.0, 0.0])
            self.started = True
        for i in range(2):
            x = self.F @ self.xs[i]
            x[1] += a_lf_world[i] * DT
            x[0] += 0.5 * a_lf_world[i] * DT * DT
            P = self.F @ self.Ps[i] @ self.F.T + self.Q
            z = np.array([p[i], v[i]])
            S = self.H @ P @ self.H.T + self.R
            K = P @ self.H.T @ np.linalg.inv(S)
            x = x + K @ (z - self.H @ x)
            P = (np.eye(4) - K @ self.H) @ P
            self.xs[i], self.Ps[i] = x, P
        return (np.array([self.xs[0][0], self.xs[1][0]]),
                np.array([self.xs[0][1], self.xs[1][1]]))


class LowPass2:
    """Critically damped 2nd-order low-pass (the disturbance observer's Q filter)."""

    def __init__(self, wc, n):
        self.wc = wc
        self.y = np.zeros(n)
        self.dy = np.zeros(n)

    def step(self, u):
        w = self.wc
        ddy = w * w * (u - self.y) - 2 * w * self.dy
        self.dy = self.dy + ddy * DT
        self.y = self.y + self.dy * DT
        return self.y


# ---------------------------------------------------------------- guidance
class LineGuidance:
    """Station keeping = a path of zero length. Velocity command = along-track speed
    (slowed by cross-track error and near the goal) + pull back onto the path."""

    def __init__(self, start, goal, speed, heading, kp=0.5, e_max=1.5, v_max=1.2,
                 a_dec=0.25, xt_slow=2.0):
        self.a, self.b = np.array(start, float), np.array(goal, float)
        self.speed, self.heading = speed, heading
        self.kp, self.e_max, self.v_max = kp, e_max, v_max
        self.a_dec, self.xt_slow = a_dec, xt_slow
        self.s = 0.0                               # progress never goes backwards

    def command(self, p):
        d = self.b - self.a
        L = float(np.linalg.norm(d))
        if L < 1e-6:
            ref, t_hat, togo, xt = self.b, np.zeros(2), 0.0, float(np.linalg.norm(p - self.b))
        else:
            t_hat = d / L
            s = float(np.clip((p - self.a) @ t_hat, self.s, min(L, self.s + 2.0)))
            self.s = s
            ref = self.a + s * t_hat
            togo = L - s
            xt = float(np.linalg.norm(p - ref))
        u = min(self.speed, math.sqrt(2 * self.a_dec * togo)) if togo > 0 else 0.0
        u *= max(0.0, 1.0 - xt / self.xt_slow)
        e = ref - p
        en = float(np.linalg.norm(e))
        if en > self.e_max:
            e = e * self.e_max / en
        v = u * t_hat + self.kp * e
        vn = float(np.linalg.norm(v))
        if vn > self.v_max:
            v = v * self.v_max / vn
        return ref, v, self.heading


# ---------------------------------------------------------------- controllers
# wf_sig_lf is THE stiffness knob: how fast the wave filter lets low-frequency motion through
CFG = {"kp_pos": 0.7, "kv": 1.8, "kpsi": 1.5, "kr": 4.0, "dob_wc": 0.8, "wf_sig_lf": 0.4}


class Controller:
    def __init__(self, kind, wave_w0):
        self.kind = kind
        self.hf = HeadingFilter()
        self.kf = None
        if kind in ("fused", "full"):
            self.kf = NavKF(use_bias=True)
        elif kind == "landmark":
            self.kf = NavKF(use_bias=False)
        self.wf = WaveFilter(wave_w0, sig_lf=CFG["wf_sig_lf"]) if kind in ("full", "landmark") else None
        self.dob = LowPass2(CFG["dob_wc"], 3)
        self.dob_out = np.zeros(3)
        self.act_model = [np.zeros(4) for _ in range(ACT_DELAY)]
        self.f_model = np.zeros(4)
        self.r_lpf = 0.0
        self.r_prev = 0.0
        # raw-GNSS controllers
        self.z_prev, self.v_fd = None, np.zeros(2)
        self.p_raw, self.v_dop = None, np.zeros(2)
        self.integ = np.zeros(2)
        self.integ_psi = 0.0
        self.p_lf, self.v_lf = np.zeros(2), np.zeros(2)
        self.ready = False

    # ---- measurements
    def on_imu(self, a_b, r):
        self.hf.predict(r)
        self.r_meas = r
        self.a_meas = a_b
        if self.kf is not None and self.kf.xs[0] is not None and self.hf.psi is not None:
            self.kf.predict(rot(self.hf.psi) @ a_b)

    def on_gnss(self, zp, zv, zpsi):
        self.hf.update(zpsi)
        if self.kind in ("gps_pid", "gps_doppler"):
            if self.z_prev is not None:
                vfd = (zp - self.z_prev) / 0.1
                self.v_fd += (vfd - self.v_fd) * (0.1 / 0.5)      # 0.5 s low-pass
            self.z_prev = zp
            self.p_raw, self.v_dop = zp, zv
            self.ready = True
            return
        if self.kind == "landmark":
            if self.kf.xs[0] is None:
                return
            self.kf.update_vel(zv)
            return
        if self.kf.xs[0] is None:
            self.kf.init(zp, zv)
            self.ready = True
        self.kf.update_pos(zp)
        self.kf.update_vel(zv)

    def on_landmark(self, rel_body, lm_map):
        if self.hf.psi is None:
            return
        p_meas = lm_map - rot(self.hf.psi) @ rel_body
        if self.kf.xs[0] is None:
            self.kf.init(p_meas, np.zeros(2))
            self.ready = True
            return
        self.kf.update_pos(p_meas, r=0.03 ** 2, with_bias=False)

    # ---- control
    def command(self, guide):
        if not self.ready or self.hf.psi is None:
            return np.zeros(3)
        psi = self.hf.psi
        R = rot(psi)
        if self.kind in ("gps_pid", "gps_doppler"):
            return self._pid(guide, psi, R)
        p, v = self.kf.p, self.kf.v
        if self.wf is not None:
            a_lf = R @ ((self.tau_applied()[:2] - D_LIN[:2] * (R.T @ self.v_lf)
                         + self.dob_out[:2]) / M[:2])
            self.p_lf, self.v_lf = self.wf.step(p, v, a_lf)
        else:
            self.p_lf, self.v_lf = p, v
        ref, v_cmd_w, psi_ref = guide.command(self.p_lf)
        # heading loop -> yaw-rate command
        r_cmd = float(np.clip(CFG["kpsi"] * wrap(psi_ref - psi), -0.6, 0.6))
        self.r_lpf += (self.r_meas - self.r_lpf) * (DT / 0.1)
        # velocity loop (body frame)
        nu = R.T @ self.v_lf
        nu_cmd = R.T @ v_cmd_w
        tau = np.zeros(3)
        tau[:2] = M[:2] * CFG["kv"] * (nu_cmd - nu) + (D_LIN[:2] + D_QUAD[:2] * np.abs(nu_cmd)) * nu_cmd
        tau[2] = M[2] * CFG["kr"] * (r_cmd - self.r_lpf) + D_LIN[2] * r_cmd
        # disturbance observer: what the IMU says happened minus what our thrust explains
        r_dot = (self.r_lpf - self.r_prev) / DT
        self.r_prev = self.r_lpf
        resid = np.zeros(3)
        resid[:2] = M[:2] * self.a_meas - self.tau_applied()[:2] + D_LIN[:2] * nu
        resid[2] = M[2] * r_dot - self.tau_applied()[2] + D_LIN[2] * self.r_lpf
        d_hat = self.dob.step(resid)
        self.dob_out = d_hat
        return tau - d_hat

    def _pid(self, guide, psi, R):
        p = self.p_raw
        v = self.v_fd if self.kind == "gps_pid" else self.v_dop
        ref, v_cmd_w, psi_ref = guide.command(p)
        e = ref - p
        en = float(np.linalg.norm(e))
        if en > 1.5:
            e = e * 1.5 / en
        wn, z = 0.6, 0.9
        m = 40.0
        kp, kd, ki = m * wn * wn, 2 * z * wn * m, m * wn ** 3 / 10
        self.integ = np.clip(self.integ + e * DT, -20 / ki, 20 / ki)
        f_w = kp * e + kd * (v_cmd_w - v) + ki * self.integ
        epsi = wrap(psi_ref - psi)
        self.integ_psi = float(np.clip(self.integ_psi + epsi * DT, -2.0, 2.0))
        n = 7.9 * epsi - 9.4 * self.r_meas + 0.8 * self.integ_psi
        tau = np.zeros(3)
        tau[:2] = R.T @ f_w
        tau[2] = n
        return tau

    def tau_applied(self):
        return B @ self.f_model

    def after_allocate(self, f_cmd):
        """The controller's own copy of the actuator model (delay + lag)."""
        self.act_model.append(f_cmd.copy())
        f_del = self.act_model.pop(0)
        self.f_model += (f_del - self.f_model) * (DT / ACT_TAU)


# ---------------------------------------------------------------- simulation
def simulate(kind, scenario, seed=7, hs=0.30, tp=1.6):
    rng_env = np.random.default_rng(seed)
    rng_sen = np.random.default_rng(seed + 1000)
    env = Environment(rng_env, hs=hs, tp=tp)
    lm = np.array([4.0, 3.0])                          # a fixed dock corner (landmark)
    if scenario == "hold":
        T = 180.0
        guide = LineGuidance((0, 0), (0, 0), 0.0, math.radians(90), kp=CFG["kp_pos"])
        push = (60.0, 62.0, np.array([0.0, -40.0]), 4.0)     # t0, t1, N (world), Nm
        sen = Sensors(rng_sen, gnss_jump_t=120.0)
    else:
        T = 60.0
        guide = LineGuidance((0, 0), (40, 0), 1.0, 0.0, kp=CFG["kp_pos"])
        push = (20.0, 22.0, np.array([0.0, 40.0]), 4.0)
        sen = Sensors(rng_sen, gnss_jump_t=None)
    ctl = Controller(kind, env.wp)
    p = np.zeros(2)
    psi = guide.heading
    nu = np.zeros(3)
    f_act = np.zeros(4)
    delay = [np.zeros(4) for _ in range(ACT_DELAY)]
    n = int(T / DT)
    log = {k: np.zeros(n) for k in ("t", "x", "y", "psi", "thrust", "sat", "xt")}
    for k in range(n):
        t = k * DT
        u_water, a_water, f_env_w, n_env = env.step(t)
        sen.step_bias(t)
        R = rot(psi)
        f_push = np.zeros(2)
        n_push = 0.0
        if push[0] <= t < push[1]:
            f_push, n_push = push[2], push[3]
        # true dynamics
        nu_r = nu - np.r_[R.T @ u_water, 0.0]
        drag = (D_LIN + D_QUAD * np.abs(nu_r)) * nu_r
        tau_thr = B @ f_act
        f_ext = np.r_[R.T @ (f_env_w + f_push), n_env + n_push]
        f_wave = np.r_[M[:2] * (R.T @ a_water), 0.0]
        cor = np.array([-M_RB[0] * nu[2] * nu[1], M_RB[1] * nu[2] * nu[0], 0.0])
        nu_dot = (tau_thr + f_ext + f_wave - drag - cor) / M
        a_body = nu_dot[:2] + np.array([-nu[2] * nu[1], nu[2] * nu[0]])
        v_world = R @ nu[:2]
        # sensors -> controller
        za, zr = sen.imu(a_body, nu[2])
        ctl.on_imu(za, zr)
        if k % 10 == 0:
            zp, zv, zpsi = sen.gnss(p, v_world, psi)
            ctl.on_gnss(zp, zv, zpsi)
            if kind == "landmark":
                ctl.on_landmark(sen.landmark(p, psi, lm), lm)
        tau = ctl.command(guide)
        f_cmd = allocate(tau)
        ctl.after_allocate(f_cmd)
        delay.append(f_cmd)
        f_del = delay.pop(0)
        f_act += (f_del - f_act) * (DT / ACT_TAU)
        # integrate
        nu = nu + nu_dot * DT
        p = p + (rot(psi) @ nu[:2]) * DT
        psi = wrap(psi + nu[2] * DT)
        log["t"][k], log["x"][k], log["y"][k], log["psi"][k] = t, p[0], p[1], psi
        log["thrust"][k] = np.sum(np.abs(f_act)) / (4 * F_FWD)
        log["sat"][k] = float(np.any(f_cmd >= F_FWD - 1e-6) or np.any(f_cmd <= F_REV + 1e-6))
        log["xt"][k] = p[1] if scenario == "path" else math.hypot(p[0], p[1])
    log["gnss_bias0"] = sen.bias
    return log


def moving_avg(x, w):
    k = int(w / DT)
    c = np.cumsum(np.r_[0.0, x])
    out = np.empty_like(x)
    for i in range(len(x)):
        j0 = max(0, i - k // 2)
        j1 = min(len(x), i + k // 2)
        out[i] = (c[j1] - c[j0]) / (j1 - j0)
    return out


def settle_time(t, d, t0, tol, hold=3.0):
    """Seconds after t0 until d stays below tol for `hold` seconds."""
    ok = d < tol
    n = int(hold / DT)
    for i in np.where(t >= t0)[0]:
        if ok[i] and np.all(ok[i:i + n]) and i + n <= len(t):
            return float(t[i] - t0)
    return float("nan")


def metrics_hold(lg):
    t = lg["t"]
    x, y = lg["x"], lg["y"]
    m = (t > 15) & ((t < 58) | (t > 80))
    xm, ym = moving_avg(x, 5.0), moving_avg(y, 5.0)
    pre = (t > 40) & (t < 60)
    cx, cy = xm[pre].mean(), ym[pre].mean()
    x1, y1 = moving_avg(x, 1.0), moving_avg(y, 1.0)
    d1 = np.hypot(x1 - cx, y1 - cy)
    pw = (t >= 60) & (t < 90)
    peak = d1[pw].max()
    ret = settle_time(t, d1, 62.0, 0.3)
    jb = (t > 105) & (t < 119)
    ja = (t > 128) & (t < 142)
    jump_shift = xm[ja].mean() - xm[jb].mean()
    return {
        "abs_err_rms_m": float(np.sqrt(np.mean(x[m] ** 2 + y[m] ** 2))),
        "wander_lf_std_m": float(np.sqrt(np.var(xm[m]) + np.var(ym[m]))),
        "wave_motion_std_m": float(np.sqrt(np.var(x[m] - xm[m]) + np.var(y[m] - ym[m]))),
        "heading_rms_deg": float(np.degrees(np.sqrt(np.mean(
            np.array([wrap(a - math.radians(90)) for a in lg["psi"][m]]) ** 2)))),
        "thrust_pct": float(100 * np.mean(lg["thrust"][m])),
        "sat_pct": float(100 * np.mean(lg["sat"][m])),
        "push_peak_m": float(peak),
        "push_return_s": float(ret),
        "gnss_jump_shift_m": float(jump_shift),
    }


def metrics_path(lg):
    t, y = lg["t"], lg["y"]
    m = (t > 8) & (t < 18)
    y0 = y[m].mean()                      # the GNSS-bias offset of the whole frame
    y1 = np.abs(moving_avg(y, 1.0) - y0)
    pw = (t >= 20) & (t < 35)
    return {
        "xt_std_pre_m": float(np.std(y[m])),
        "push_peak_m": float(np.max(y1[pw])),
        "push_return_s": settle_time(t, y1, 22.0, 0.3),
        "heading_rms_deg": float(np.degrees(np.sqrt(np.mean(lg["psi"][(t > 8)] ** 2)))),
        "thrust_pct": float(100 * np.mean(lg["thrust"][t > 8])),
    }


def free_float_check(seed=7):
    rng = np.random.default_rng(seed)
    env = Environment(rng)
    p, nu = np.zeros(2), np.zeros(3)
    xs = []
    for k in range(int(60 / DT)):
        u_w, a_w, _, _ = env.step(k * DT)
        nu_r = nu - np.r_[u_w, 0.0]
        drag = (D_LIN + D_QUAD * np.abs(nu_r)) * nu_r
        nu_dot = (np.r_[M[:2] * a_w, 0.0] - drag) / M
        nu = nu + nu_dot * DT
        p = p + nu[:2] * DT
        xs.append(p.copy())
    xs = np.array(xs)
    xm = np.c_[moving_avg(xs[:, 0], 5.0), moving_avg(xs[:, 1], 5.0)]
    osc = xs - xm
    return float(np.sqrt(np.mean(np.sum(osc ** 2, axis=1))))


if __name__ == "__main__":
    kinds = ["gps_pid", "gps_doppler", "fused", "full", "landmark"]
    hs = float(sys.argv[2]) if len(sys.argv) > 2 else 0.30
    tp = float(sys.argv[3]) if len(sys.argv) > 3 else 1.6
    out = {}
    print(f"waves Hs {hs} m, Tp {tp} s")
    for kd in kinds:
        lg = simulate(kd, "hold", hs=hs, tp=tp)
        mt = metrics_hold(lg)
        out["hold_" + kd] = lg
        print("HOLD", kd, {k: round(v, 3) for k, v in mt.items()})
    for kd in kinds[:4]:
        lg = simulate(kd, "path", hs=hs, tp=tp)
        mt = metrics_path(lg)
        out["path_" + kd] = lg
        print("PATH", kd, {k: round(v, 3) for k, v in mt.items()})
    np.savez(sys.argv[1] if len(sys.argv) > 1 else "results.npz",
             **{f"{k}__{f}": v for k, lg in out.items() for f, v in lg.items()})
