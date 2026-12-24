"""Closed loop without ROS: boat model + guidance core + DP controller core, at the rates the
nodes run (plant 100 Hz, control and guidance 50 Hz). Used by the tests and the heading-lock
study (tools/studies/heading_lock). Same code paths as the nodes, minus message passing.
"""
from __future__ import annotations

import dataclasses
import math
from typing import Callable, Dict, List, Optional

import numpy as np

from asv_control.core.dp import Config, DPController, Ref, State
from asv_guidance.core.reference import GuidanceConfig, Nav, ReferenceGenerator

from .boat_model import Boat, Hull, Sea, wrap


@dataclasses.dataclass
class Run:
    t: np.ndarray
    x: np.ndarray
    y: np.ndarray
    psi: np.ndarray
    psi_ref: np.ndarray
    lock: np.ndarray
    xt: np.ndarray
    thrust: np.ndarray
    sat: np.ndarray
    seg: np.ndarray
    events: List[tuple]
    done_t: float

    def heading_err(self) -> np.ndarray:
        return np.array([wrap(a - b) for a, b in zip(self.psi, self.psi_ref)])


def lf(x: np.ndarray, dt: float, window_s: float = 2.0) -> np.ndarray:
    k = max(1, int(window_s / dt))
    return np.convolve(x, np.ones(k) / k, mode='same')


def simulate(goal: Callable[[ReferenceGenerator, Boat], None], T: float, sea: Optional[Sea] = None,
             hull: Optional[Hull] = None, ctl_cfg: Optional[Config] = None,
             gd_cfg: Optional[GuidanceConfig] = None, start=(0.0, 0.0, 0.0),
             force_lock_profile: bool = False, pushes=(), seed: int = 11, replan=None,
             odom_error: Optional[Callable[[float], tuple]] = None) -> Run:
    """odom_error(t) -> (dx, dy, dpsi) added to the odometry the controller and guidance see:
    a GNSS jump that reached odom, or a heading source hand-over (PLAN.md feature 1)."""
    boat = Boat(hull, sea, *start, seed=seed)
    ctl = DPController(ctl_cfg or Config())
    gen = ReferenceGenerator(gd_cfg or GuidanceConfig())
    goal(gen, boat)
    dt_p, dt_c = 0.01, 0.02
    n = int(T / dt_p)
    rows: Dict[str, list] = {k: [] for k in ('t', 'x', 'y', 'psi', 'psi_ref', 'lock', 'xt', 'thrust', 'sat', 'seg')}
    events: List[tuple] = []
    done_t = float('nan')
    pushes = sorted(pushes)
    for k in range(n):
        t = k * dt_p
        for p in pushes:
            if abs(t - p[0]) < dt_p / 2:
                boat.push(*p[1:])
        if k % 2 == 0:
            x, y, psi, u, v, r = boat.odometry()
            if odom_error is not None:
                ex, ey, epsi = odom_error(t)
                x, y, psi = x + ex, y + ey, wrap(psi + epsi)
            ax, ay, rr = boat.imu()
            if replan is not None:
                replan(gen, boat, t)
            ref, st = gen.step(Nav(x, y, psi, r), t, dt_c)
            for e in st.events:
                events.append((round(t, 2),) + e)
            if st.done and math.isnan(done_t):
                done_t = t
            if ref is None or st.done:
                out = ctl.neutral(dt_c)
                pr = psi
            else:
                mode = 4 if force_lock_profile else ref.heading_mode
                out = ctl.step(State(x, y, psi, u, v, r), np.array([ax, ay]),
                               Ref(ref.x, ref.y, ref.psi, ref.vx, ref.vy, ref.r, mode, ref.wave_filter,
                                   ref.max_speed, ref.position_mode), dt_c)
                pr = ref.psi
            boat.command(out.surge, out.sway, out.yaw)
            for key, val in (('t', t), ('x', boat.p[0]), ('y', boat.p[1]), ('psi', boat.psi), ('psi_ref', pr),
                             ('lock', st.lock), ('xt', st.cross_track if st.mode == 'FOLLOW' else st.position_error),
                             ('thrust', out.thrust_used), ('sat', out.saturated), ('seg', st.segment)):
                rows[key].append(val)
        boat.step(dt_p)
    a = {k: np.array(v, float) for k, v in rows.items()}
    return Run(**a, events=events, done_t=done_t)


def square(side: float, speed: float, heading_lock: bool = True, laps: int = 1):
    def goal(gen: ReferenceGenerator, boat: Boat):
        wps = [(side, 0.0), (side, side), (0.0, side), (0.0, 0.0)] * laps
        gen.follow(wps, start=tuple(boat.p), speed=speed, heading_lock=heading_lock)
    return goal


def hold_here(heading_lock: bool = True, hold_position: bool = True, hold_heading: bool = True):
    def goal(gen: ReferenceGenerator, boat: Boat):
        gen.hold(boat.p[0], boat.p[1], boat.psi, heading_lock=heading_lock, hold_position=hold_position,
                 hold_heading=hold_heading)
    return goal
