"""3-DOF OmniX boat in wind chop: the plant the control stack is tested against. ROS-free.

From the station-keeping study (tools/studies/dp_station_keeping/dp_study.py, C-008), made
into a reusable model with an ArduPilot-like OmniX mixer in front of the thrusters, so the
whole chain (allocator -> normalized throttle/lateral/steering -> mixer -> T200s) is exercised.

Every number is GUESS until system identification (T-401): hull mass, added mass, drag,
thruster thrust, delay and lag. The comparisons in the tests are the point, not the numbers.
Frames: world = odom (ENU, x east, y north), body = FLU (REP-103); yaw ENU, CCW positive.
"""
from __future__ import annotations

import dataclasses
import math
from typing import Optional, Tuple

import numpy as np

from asv_control.core.omnix import CORNERS, ardupilot_mix, to_ardupilot

G = 9.81


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def rot(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]])


@dataclasses.dataclass
class Hull:
    """GUESS values (study): ~33 kg boat with four T200s in the OmniX layout."""
    m_rb: Tuple[float, float, float] = (30.0, 30.0, 2.5)        # kg, kg, kg m^2
    m_a: Tuple[float, float, float] = (3.0, 15.0, 1.0)          # added mass
    d_lin: Tuple[float, float, float] = (8.0, 20.0, 3.0)
    d_quad: Tuple[float, float, float] = (20.0, 60.0, 3.0)
    # thruster position per corner [m, body FLU] (GUESS until measured); the OmniX layout: forward
    # thrust of the front-left thruster pushes the bow to the right (PLAN.md feature 3: check on the hull)
    corner_xy: Tuple[Tuple[str, float, float], ...] = (('front_right', 0.35, -0.25), ('rear_right', -0.35, -0.25),
                                                       ('rear_left', -0.35, 0.25), ('front_left', 0.35, 0.25))
    f_fwd: float = 51.0           # N per T200 forward at 16 V (SPEC-ish), GUESS for our props
    f_rev: float = 40.0           # N reverse
    deadband: float = 0.05        # fraction of full input with no thrust (ESC deadband)
    expo: float = 1.15            # thrust curve: (|u|)^expo above the deadband (controller assumes linear)
    delay_s: float = 0.06         # RC override -> autopilot -> ESC
    lag_s: float = 0.08           # ESC + propeller spin-up

    @property
    def M(self) -> np.ndarray:
        return np.array(self.m_rb) + np.array(self.m_a)


# vectored X: front-left and rear-right push forward-right, the other two forward-left
_DIRS = {'front_left': (1, -1), 'rear_right': (1, -1), 'front_right': (1, 1), 'rear_left': (1, 1)}


def omnix_geometry(h: Hull) -> np.ndarray:
    """B (3 x 4, columns in CORNERS order): surge force, sway force, yaw moment per newton of
    each thruster's thrust, in our convention (FLU, CCW +)."""
    c = math.sqrt(0.5)
    xy = {name: (x, y) for name, x, y in h.corner_xy}
    B = np.zeros((3, 4))
    for k, corner in enumerate(CORNERS):
        dx, dy = (c * _DIRS[corner][0], c * _DIRS[corner][1])
        x, y = xy[corner]
        B[:, k] = (dx, dy, x * dy - y * dx)
    return B


def mixer(surge: float, sway: float, yaw: float) -> np.ndarray:
    """Our command -> what the four thrusters get (CORNERS order), the way the gate and ArduPilot
    will do it: convert signs once (to_ardupilot), then the firmware's OmniX mixer."""
    out = ardupilot_mix(*to_ardupilot(surge, sway, yaw))
    return np.array([out[c] for c in CORNERS])


def thrust_curve(u: np.ndarray, h: Hull) -> np.ndarray:
    a = np.clip(np.abs(u), 0.0, 1.0)
    eff = np.clip((a - h.deadband) / (1.0 - h.deadband), 0.0, 1.0) ** h.expo
    return np.where(u >= 0, eff * h.f_fwd, -eff * h.f_rev)


@dataclasses.dataclass
class Sea:
    hs: float = 0.3               # significant wave height [m]
    tp: float = 1.6               # peak period [s]
    wave_from_deg: float = 210.0  # compass-free: ENU direction the waves come FROM
    current: Tuple[float, float] = (0.12, 0.08)       # m/s, world
    wind_force: float = 6.0       # mean wind + drift force on the hull [N]
    wind_from_deg: float = 240.0  # ENU direction the wind comes from
    yaw_moment: float = 0.5       # mean environmental yaw moment [N m] (asymmetric windage)
    gust_sigma: float = 3.0       # N
    seed: int = 7


class Environment:
    """Waves (a small hull follows the water particle motion), current, wind, gusts, drift."""

    def __init__(self, sea: Sea):
        rng = np.random.default_rng(sea.seed)
        self.sea, self.rng = sea, rng
        hs, tp = sea.hs, sea.tp
        self.wp = 2 * math.pi / tp
        n = 40
        w = np.linspace(0.55 * self.wp, 2.6 * self.wp, n)
        dw = w[1] - w[0]
        s = (5.0 / 16.0) * hs ** 2 * self.wp ** 4 * w ** -5 * np.exp(-1.25 * (self.wp / w) ** 4)
        amp = np.sqrt(2 * s * dw)
        lam = 2 * math.pi * G / w ** 2
        x = math.pi * 1.0 / lam
        amp = amp * np.clip(np.sin(x) / x, 0.0, 1.0)
        prop = math.radians(sea.wave_from_deg + 180.0)
        self.w, self.amp = w, amp
        self.dir = prop + rng.uniform(-math.radians(25), math.radians(25), n)
        self.phase = rng.uniform(0, 2 * math.pi, n)
        self.yaw_phase = rng.uniform(0, 2 * math.pi, n)
        self.prop = prop
        wd = math.radians(sea.wind_from_deg + 180.0)
        self.wind = sea.wind_force * np.array([math.cos(wd), math.sin(wd)])
        self.gust = np.zeros(2)
        self.gust_n = 0.0

    def step(self, t: float, dt: float):
        arg = self.w * t + self.phase
        cd, sd = np.cos(self.dir), np.sin(self.dir)
        vel = self.amp * self.w * np.cos(arg)
        acc = -self.amp * self.w ** 2 * np.sin(arg)
        u_w = np.array([np.sum(vel * cd), np.sum(vel * sd)])
        a_w = np.array([np.sum(acc * cd), np.sum(acc * sd)])
        n_wave = 6.0 * np.sum(self.amp * np.sin(self.w * t + self.yaw_phase))
        k = dt / 4.0
        self.gust += -k * self.gust + self.sea.gust_sigma * math.sqrt(2 * k) * self.rng.standard_normal(2)
        self.gust_n += -k * self.gust_n + 0.4 * math.sqrt(2 * k) * self.rng.standard_normal()
        f_world = self.wind + self.gust
        n_env = self.sea.yaw_moment + self.gust_n + n_wave
        return np.array(self.sea.current) + u_w, a_w, f_world, n_env


class Boat:
    """The plant. step(dt) with the latest normalized command; read the state and sensors."""

    def __init__(self, hull: Optional[Hull] = None, sea: Optional[Sea] = None,
                 x: float = 0.0, y: float = 0.0, psi: float = 0.0, seed: int = 11):
        self.h = hull or Hull()
        self.env = Environment(sea or Sea())
        self.B = omnix_geometry(self.h)
        self.M = self.h.M
        self.p = np.array([x, y], float)
        self.psi = float(psi)
        self.nu = np.zeros(3)                 # u, v, r body
        self.nu_dot = np.zeros(3)
        self.f_act = np.zeros(4)              # thrust after lag [N]
        self.cmd = np.zeros(3)                # latest normalized surge, sway, yaw
        self._pipe = []                       # delayed motor commands
        self._target = np.zeros(4)
        self.t = 0.0
        self.push_until = -1.0
        self.push_f = np.zeros(2)             # world N
        self.push_n = 0.0
        self.rng = np.random.default_rng(seed)

    def command(self, surge: float, sway: float, yaw: float) -> None:
        self.cmd = np.clip(np.array([surge, sway, yaw], float), -1.0, 1.0)

    def push(self, fx: float, fy: float, n: float = 0.0, duration_s: float = 2.0) -> None:
        """A hand push: world-frame force [N] and yaw moment [N m] for duration_s."""
        self.push_f, self.push_n, self.push_until = np.array([fx, fy], float), float(n), self.t + duration_s

    def step(self, dt: float) -> None:
        h = self.h
        motors = mixer(*self.cmd)
        self._pipe.append((self.t + h.delay_s, thrust_curve(motors, h)))
        while self._pipe and self._pipe[0][0] <= self.t:
            self._target = self._pipe.pop(0)[1]
        self.f_act = self.f_act + (self._target - self.f_act) * min(1.0, dt / h.lag_s)
        u_water, a_water, f_env_w, n_env = self.env.step(self.t, dt)
        R = rot(self.psi)
        f_push, n_push = (self.push_f, self.push_n) if self.t < self.push_until else (np.zeros(2), 0.0)
        nu = self.nu
        nu_r = nu - np.r_[R.T @ u_water, 0.0]
        drag = (np.array(h.d_lin) + np.array(h.d_quad) * np.abs(nu_r)) * nu_r
        tau_thr = self.B @ self.f_act
        f_ext = np.r_[R.T @ (f_env_w + f_push), n_env + n_push]
        f_wave = np.r_[self.M[:2] * (R.T @ a_water), 0.0]
        m_rb = np.array(h.m_rb)
        cor = np.array([-m_rb[0] * nu[2] * nu[1], m_rb[1] * nu[2] * nu[0], 0.0])
        self.nu_dot = (tau_thr + f_ext + f_wave - drag - cor) / self.M
        self.nu = nu + self.nu_dot * dt
        self.p = self.p + (R @ self.nu[:2]) * dt
        self.psi = wrap(self.psi + self.nu[2] * dt)
        self.t += dt

    # ---------------------------------------------------------------- what sensors see
    def body_accel(self) -> np.ndarray:
        """Kinematic acceleration in the body frame (what a level accelerometer measures,
        gravity removed): nu_dot + omega x v."""
        nu = self.nu
        return self.nu_dot[:2] + np.array([-nu[2] * nu[1], nu[2] * nu[0]])

    def odometry(self, pos_sigma: float = 0.02, vel_sigma: float = 0.02, yaw_sigma: float = 0.003):
        """(x, y, psi, u, v, r) as a fused odom estimate would give them, with white noise."""
        r = self.rng
        return (self.p[0] + pos_sigma * r.standard_normal(), self.p[1] + pos_sigma * r.standard_normal(),
                wrap(self.psi + yaw_sigma * r.standard_normal()),
                self.nu[0] + vel_sigma * r.standard_normal(), self.nu[1] + vel_sigma * r.standard_normal(),
                self.nu[2] + math.radians(0.05) * r.standard_normal())

    def imu(self, acc_sigma: float = 0.012):
        """(ax, ay, r) body: horizontal specific force (level boat) and yaw rate, with noise."""
        a = self.body_accel() + acc_sigma * self.rng.standard_normal(2)
        return a[0], a[1], self.nu[2] + math.radians(0.025) * self.rng.standard_normal()
