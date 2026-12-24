"""Dynamic positioning core (F-01 Hold-Fast, C-008), with the heading-lock profile (F-41).

ROS-free; one call per control period:

    ctl = DPController(Config())
    out = ctl.step(state, accel_body, ref, dt)      # -> Output(surge, sway, yaw, ...)

Chain (study tools/studies/dp_station_keeping, adopted as C-008):
  odom state --> wave filter (SMOOTH) or bypass (STIFF) --> low-frequency pose and velocity
  position loop (world): v_cmd = v_ref + kp_pos * e   (e capped: bounded pull-back after a push)
  velocity loop (body):  tau = M kv (v_cmd - v) + damping feed-forward - disturbance estimate
  heading loop:          r_cmd = kpsi e_psi + r_ref;  N = I kr (r_cmd - r) + D r_cmd - d_N (+ lock integral)
  disturbance observer:  what the accelerometer says happened minus what our thrust explains
  allocator:             wrench -> normalized OmniX inputs, heading first, ArduPilot's mixer never saturates

Heading lock (F-41). The reference says HEADING_LOCKED when guidance has a heading that will stay
constant (a straight leg of >= 10 s, a settled hold). Only then the heading loop switches to the
lock profile: stiffer gains, a faster yaw disturbance observer and a bounded integral. Those are
what remove the last degrees of heading error against wind and gusts, and exactly what makes a
turn overshoot and wind up, which is why guidance unlocks before every corner.
Units SI, angles rad, world = odom ENU, body = FLU (conventions).
"""
from __future__ import annotations

import dataclasses
import math
from typing import List, Optional, Tuple

import numpy as np

# Reference modes (mirror asv_interfaces/Reference)
HEADING_HOLD, HEADING_ALONG_PATH, HEADING_AT_POINT, HEADING_FREE, HEADING_LOCKED = range(5)
FILTER_SMOOTH, FILTER_STIFF = 0, 1
POSITION_HOLD, POSITION_TRACK, POSITION_FREE = 0, 1, 2


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


@dataclasses.dataclass
class Config:
    # boat model as the controller believes it (GUESS until T-401 system identification)
    mass: Tuple[float, float, float] = (33.0, 45.0, 3.5)          # rigid + added: surge, sway [kg], yaw [kg m^2]
    d_lin: Tuple[float, float, float] = (8.0, 20.0, 3.0)
    d_quad: Tuple[float, float, float] = (20.0, 60.0, 3.0)
    # allocator: force per unit of normalized input (GUESS: 4 x T200 OmniX, 51 N fwd / 40 N rev)
    gain_surge_fwd: float = 144.0     # N at throttle +1
    gain_surge_rev: float = 113.0     # N at throttle -1
    gain_sway: float = 129.0          # N at lateral +-1
    gain_yaw: float = 77.0            # N m at steering +-1
    yaw_max: float = 0.6              # share of the input budget heading may take
    slew_per_s: float = 4.0           # max change of each normalized input per second
    act_delay_s: float = 0.06         # actuator model for the observer (delay + lag)
    act_lag_s: float = 0.08
    # gains (study CFG, tuned on the GUESS model)
    kp_pos: float = 0.7               # 1/s
    kv: float = 1.8                   # 1/s
    kpsi: float = 2.4                 # 1/s (heading-lock study: 1.5 left 2x the mean heading error)
    kr: float = 5.0                   # 1/s
    v_max: float = 1.5                # m/s, position loop output
    r_max: float = 0.6                # rad/s
    e_pos_max: float = 1.5            # m, position error used by the loop (pull-back cap)
    dob_wc: float = 0.8               # rad/s, disturbance observer bandwidth
    dob_frame: str = 'auto'           # translation estimate filtered in: 'body' | 'world' | 'auto' (D-024):
                                      # auto = world while the heading is free (a spinning bow: wind and
                                      # current keep their direction), body otherwise (on a path the
                                      # estimate also holds hull-fixed model error, which turns with it)
    # wave filter
    wave_w0: float = 2 * math.pi / 1.6   # rad/s, wave peak frequency (T-402 will estimate it)
    wf_sig_lf: float = 0.4            # the stiffness knob (study figure 2)
    # heading-lock profile (F-41)
    lock_kpsi_scale: float = 1.0      # study: extra stiffness on top of the base gains oscillates
    lock_kr_scale: float = 1.0
    lock_dob_scale: float = 1.0
    lock_ki: float = 0.0              # N m per rad s; study: no gain over the observer, worse worst case
    lock_i_max: float = 4.0           # N m
    unlock_i_tau: float = 3.0         # s: the integral fades after unlock (no step at release)

    @property
    def M(self) -> np.ndarray:
        return np.array(self.mass, float)


@dataclasses.dataclass
class State:
    """Odom-frame estimate (from /odometry/local): pose and body velocities."""
    x: float
    y: float
    psi: float
    u: float
    v: float
    r: float


@dataclasses.dataclass
class Ref:
    x: float
    y: float
    psi: float
    vx: float = 0.0                   # velocity feed-forward in the reference pose's frame [m/s]
    vy: float = 0.0
    r: float = 0.0                    # yaw-rate feed-forward [rad/s]
    heading_mode: int = HEADING_HOLD
    wave_filter: int = FILTER_SMOOTH
    max_speed: float = 0.0            # 0 = config v_max
    position_mode: int = POSITION_HOLD


@dataclasses.dataclass
class Output:
    surge: float
    sway: float
    yaw: float
    wrench: Tuple[float, float, float]
    saturated: bool
    heading_locked: bool
    position_error: float
    heading_error: float
    disturbance: Tuple[float, float, float]
    lock_integral: float
    thrust_used: float


# ---------------------------------------------------------------------- building blocks
class Allocator:
    """Body wrench -> normalized OmniX throttle / lateral / steering.

    ArduPilot's omni mixer adds the three inputs with factors +-1 per motor and scales all
    motors down when one exceeds 1, which would bend the wrench direction. Keeping
    |surge| + |sway| + |yaw| <= 1 means it never does. Heading gets its share first (up to
    yaw_max); translation is scaled as a whole into what is left (direction kept)."""

    def __init__(self, cfg: Config):
        self.c = cfg
        self.out = np.zeros(3)

    def to_inputs(self, tau: np.ndarray) -> Tuple[np.ndarray, bool]:
        c = self.c
        yaw = float(np.clip(tau[2] / c.gain_yaw, -c.yaw_max, c.yaw_max))
        sat = abs(tau[2] / c.gain_yaw) > c.yaw_max + 1e-9
        s = tau[0] / (c.gain_surge_fwd if tau[0] >= 0 else c.gain_surge_rev)
        w = tau[1] / c.gain_sway
        budget = 1.0 - abs(yaw)
        tot = abs(s) + abs(w)
        if tot > budget:
            k = budget / tot
            s, w = s * k, w * k
            sat = True
        return np.array([s, w, yaw]), sat

    def to_wrench(self, inp: np.ndarray) -> np.ndarray:
        c = self.c
        return np.array([inp[0] * (c.gain_surge_fwd if inp[0] >= 0 else c.gain_surge_rev),
                         inp[1] * c.gain_sway, inp[2] * c.gain_yaw])

    def step(self, tau: np.ndarray, dt: float) -> Tuple[np.ndarray, bool]:
        want, sat = self.to_inputs(tau)
        lim = self.c.slew_per_s * dt
        self.out = self.out + np.clip(want - self.out, -lim, lim)
        return self.out.copy(), sat

    def reset(self) -> None:
        self.out = np.zeros(3)


class ActuatorModel:
    """The controller's copy of delay + lag, so the observer compares the accelerometer with
    the thrust that is acting now, not the one just commanded."""

    def __init__(self, delay_s: float, lag_s: float):
        self.delay, self.lag = delay_s, lag_s
        self.pipe: List[Tuple[float, np.ndarray]] = []
        self.t = 0.0
        self.target = np.zeros(3)
        self.value = np.zeros(3)

    def step(self, wrench_cmd: np.ndarray, dt: float) -> np.ndarray:
        self.t += dt
        self.pipe.append((self.t + self.delay, wrench_cmd.copy()))
        while self.pipe and self.pipe[0][0] <= self.t:
            self.target = self.pipe.pop(0)[1]
        self.value = self.value + (self.target - self.value) * min(1.0, dt / self.lag)
        return self.value


class LowPass2:
    """Critically damped 2nd-order low-pass per channel (the observer's Q filter)."""

    def __init__(self, n: int):
        self.y = np.zeros(n)
        self.dy = np.zeros(n)

    def step(self, u: np.ndarray, wc: np.ndarray, dt: float) -> np.ndarray:
        # semi-implicit Euler, sub-stepped so a large dt (late callback) stays stable
        n = max(1, int(math.ceil(dt * float(np.max(wc)) / 0.2)))
        h = dt / n
        for _ in range(n):
            self.dy = self.dy + (wc * wc * (u - self.y) - 2 * wc * self.dy) * h
            self.y = self.y + self.dy * h
        return self.y


class WaveFilter:
    """Low-frequency / wave-frequency split per world axis, state [pL, vL, pW, vW]; pW is a
    damped oscillator at the wave peak frequency. The controller acts on pL, vL only: it holds
    the mean and rides the jiggle instead of fighting every wave (study: 10 vs 13 % thrust,
    no saturation; Hold-Fast study: fighting waves doubles motion)."""

    def __init__(self, w0: float, sig_lf: float, zeta: float = 0.3, sig_w: float = 0.65,
                 r_pos: float = 0.03, r_vel: float = 0.03):
        self.w0, self.zeta, self.sig_lf, self.sig_w = w0, zeta, sig_lf, sig_w
        self.R = np.diag([r_pos ** 2, r_vel ** 2])
        self.H = np.array([[1.0, 0, 1.0, 0], [0, 1.0, 0, 1.0]])
        self.xs = [np.zeros(4), np.zeros(4)]
        self.Ps = [np.diag([1.0, 0.1, 0.05, 0.1]) for _ in range(2)]
        self.started = False

    def reset(self) -> None:
        self.started = False
        self.Ps = [np.diag([1.0, 0.1, 0.05, 0.1]) for _ in range(2)]

    def step(self, p: np.ndarray, v: np.ndarray, a_lf: np.ndarray, dt: float):
        if not self.started:
            self.xs = [np.array([p[i], v[i], 0.0, 0.0]) for i in range(2)]
            self.started = True
        A = np.zeros((4, 4))
        A[0, 1] = 1
        A[2, 3] = 1
        A[3, 2] = -self.w0 ** 2
        A[3, 3] = -2 * self.zeta * self.w0
        F = np.eye(4) + A * dt + 0.5 * (A @ A) * dt * dt
        Q = np.diag([1e-7, self.sig_lf ** 2 * dt, 1e-7, self.sig_w ** 2 * dt])
        for i in range(2):
            x = F @ self.xs[i]
            x[1] += a_lf[i] * dt
            x[0] += 0.5 * a_lf[i] * dt * dt
            P = F @ self.Ps[i] @ F.T + Q
            z = np.array([p[i], v[i]])
            S = self.H @ P @ self.H.T + self.R
            K = P @ self.H.T @ np.linalg.inv(S)
            self.xs[i] = x + K @ (z - self.H @ x)
            self.Ps[i] = (np.eye(4) - K @ self.H) @ P
        return (np.array([self.xs[0][0], self.xs[1][0]]), np.array([self.xs[0][1], self.xs[1][1]]))


# ---------------------------------------------------------------------- the controller
class DPController:

    def __init__(self, cfg: Optional[Config] = None):
        self.c = cfg or Config()
        self.alloc = Allocator(self.c)
        self.act = ActuatorModel(self.c.act_delay_s, self.c.act_lag_s)
        self.wf = WaveFilter(self.c.wave_w0, self.c.wf_sig_lf)
        if self.c.dob_frame not in ('auto', 'body', 'world'):
            raise ValueError(f"dob_frame must be 'auto', 'body' or 'world', not {self.c.dob_frame!r}")
        self.dob = LowPass2(3)
        self.dob_in_world = False
        self.d_hat = np.zeros(3)
        self.r_lpf = 0.0
        self.r_prev: Optional[float] = None
        self.i_lock = 0.0
        self.v_lf = np.zeros(2)
        self.p_lf: Optional[np.ndarray] = None
        self.locked = False

    def reset(self) -> None:
        """Forget dynamic state (after a stop, before a new activation)."""
        self.__init__(self.c)

    def neutral(self, dt: float) -> Output:
        """No reference: zero thrust (slewed), observers keep running on the next real step."""
        inp, _ = self.alloc.step(np.zeros(3), dt)
        self.act.step(self.alloc.to_wrench(inp), dt)
        return Output(float(inp[0]), float(inp[1]), float(inp[2]), (0.0, 0.0, 0.0), False, False,
                      0.0, 0.0, tuple(self.d_hat), 0.0, 0.0)

    def step(self, s: State, accel_body: Optional[np.ndarray], ref: Ref, dt: float) -> Output:
        c = self.c
        M = c.M
        D = np.array(c.d_lin)
        Dq = np.array(c.d_quad)
        R = rot(s.psi)
        p = np.array([s.x, s.y])
        nu = np.array([s.u, s.v])
        v_w = R @ nu
        tau_applied = self.act.value

        # ---- low-frequency motion (wave filter) or raw (STIFF)
        if ref.wave_filter == FILTER_STIFF:
            p_lf, v_lf = p, v_w
            self.wf.reset()
        else:
            nu_prev = R.T @ self.v_lf               # one drag model everywhere (E-033)
            a_lf = R @ ((tau_applied[:2] - (D[:2] + Dq[:2] * np.abs(nu_prev)) * nu_prev + self.d_hat[:2]) / M[:2])
            p_lf, v_lf = self.wf.step(p, v_w, a_lf, dt)
        self.p_lf, self.v_lf = p_lf, v_lf

        # ---- position loop (world) -> velocity command
        ref_p = np.array([ref.x, ref.y])
        e = ref_p - p_lf
        en = float(np.linalg.norm(e))
        if en > c.e_pos_max:
            e = e * (c.e_pos_max / en)
        v_ref_w = rot(ref.psi) @ np.array([ref.vx, ref.vy])
        v_cmd_w = v_ref_w + c.kp_pos * e
        vmax = ref.max_speed if ref.max_speed > 0 else c.v_max
        vn = float(np.linalg.norm(v_cmd_w))
        if vn > vmax:
            v_cmd_w = v_cmd_w * (vmax / vn)

        # ---- heading loop, lock profile only while the reference is locked
        locked = ref.heading_mode == HEADING_LOCKED
        if locked and not self.locked:
            self.i_lock = 0.0                       # a fresh lock starts from the observer's estimate
        self.locked = locked
        kpsi = c.kpsi * (c.lock_kpsi_scale if locked else 1.0)
        kr = c.kr * (c.lock_kr_scale if locked else 1.0)
        e_psi = wrap(ref.psi - s.psi)
        r_cmd = float(np.clip(kpsi * e_psi + ref.r, -c.r_max, c.r_max))
        self.r_lpf += (s.r - self.r_lpf) * min(1.0, dt / 0.1)
        if locked:
            self.i_lock = float(np.clip(self.i_lock + c.lock_ki * e_psi * dt, -c.lock_i_max, c.lock_i_max))
        else:
            self.i_lock *= math.exp(-dt / c.unlock_i_tau)

        # ---- velocity loop (body) -> wrench
        nu_lf = R.T @ v_lf
        nu_cmd = R.T @ v_cmd_w
        tau = np.zeros(3)
        tau[:2] = M[:2] * c.kv * (nu_cmd - nu_lf) + (D[:2] + Dq[:2] * np.abs(nu_cmd)) * nu_cmd
        tau[2] = M[2] * kr * (r_cmd - self.r_lpf) + D[2] * r_cmd + self.i_lock
        free_pos = ref.position_mode == POSITION_FREE
        free_yaw = ref.heading_mode == HEADING_FREE
        if free_pos:                                # hold heading alone: no translation thrust at all
            tau[:2] = 0.0
        if free_yaw:                                # hold position alone: the bow swings (F-07 later)
            tau[2] = 0.0
            self.i_lock = 0.0

        # ---- disturbance observer: what happened minus what our thrust explains
        r_dot = 0.0 if self.r_prev is None or dt <= 0 else (self.r_lpf - self.r_prev) / dt
        self.r_prev = self.r_lpf
        resid = np.zeros(3)
        world = c.dob_frame == 'world' or (c.dob_frame == 'auto' and free_yaw)
        if world != self.dob_in_world:             # change frames without a jump: rotate the state
            Q = R if world else R.T
            self.dob.y[:2], self.dob.dy[:2] = Q @ self.dob.y[:2], Q @ self.dob.dy[:2]
            self.dob_in_world = world
        if accel_body is not None:
            # same drag model as the feed-forward (linear + quadratic), on the wave-filtered velocity:
            # with linear drag only the observer took quadratic drag for an outside push (boat 20-30 %
            # fast); on the raw velocity the waves' orbital motion inflates |v|v (10 % slow) (E-033)
            nu_d = R.T @ v_lf
            resid[:2] = (M[:2] * np.asarray(accel_body)[:2] - tau_applied[:2]
                         + (D[:2] + Dq[:2] * np.abs(nu_d)) * nu_d)
            if world:
                resid[:2] = R @ resid[:2]
        else:                                       # degraded: no accelerometer, observer holds
            resid[:2] = self.dob.y[:2]
        resid[2] = M[2] * r_dot - tau_applied[2] + D[2] * self.r_lpf
        wc = np.array([c.dob_wc, c.dob_wc, c.dob_wc * (c.lock_dob_scale if locked else 1.0)])
        est = self.dob.step(resid, wc, dt).copy()
        if world:
            est[:2] = R.T @ est[:2]
        self.d_hat = est                            # body frame, as the loops use it
        comp = self.d_hat.copy()                    # cancel the disturbance only on axes we control
        if free_pos:
            comp[:2] = 0.0
        if free_yaw:
            comp[2] = 0.0
        tau = tau - comp

        # ---- allocation and the observer's actuator model
        inp, sat = self.alloc.step(tau, dt)
        self.act.step(self.alloc.to_wrench(inp), dt)
        return Output(float(inp[0]), float(inp[1]), float(inp[2]), (float(tau[0]), float(tau[1]), float(tau[2])),
                      bool(sat), locked, 0.0 if free_pos else float(np.linalg.norm(ref_p - p)),
                      0.0 if free_yaw else float(e_psi),
                      (float(self.d_hat[0]), float(self.d_hat[1]), float(self.d_hat[2])), float(self.i_lock),
                      float(min(1.0, abs(inp[0]) + abs(inp[1]) + abs(inp[2]))))
