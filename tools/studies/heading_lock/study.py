#!/usr/bin/env python3
"""Heading-lock study (F-41): does locking the heading on long legs help, and should the
lock be released at corners?

Closed loop without ROS (asv_sim.core.closed_loop): 3-DOF OmniX boat model + guidance core +
DP controller core. A 30 m square at 0.8 m/s in wind chop with a steady 3 N m yaw moment and
gusts; 2 seeds per case. Table 1: a straight transit re-planned every 0.5 s (a planner's normal behaviour), lock vs no
lock. Table 2: a 30 m square: heading gains (study C-008 vs retuned) and whether the lock
should also add an integral to the heading loop.
Cases: nominal model; mismatch (true yaw inertia x2, thrust -25 %, delay 0.12 s) to see what
happens when the controller's model is wrong, as it will be before system identification.
Metrics on the straight-leg periods (where the lock run was LOCKED, same seed):
  LF   = RMS of the 2-s average heading error (is the boat pointing the right way)
  raw  = RMS of the instantaneous heading error (includes the wave-frequency jiggle)
  corner = largest heading error within 6 s after each corner
All numbers come from a GUESS model: the comparison is the result, not the values.

Run: python3 tools/studies/heading_lock/study.py   (about 2 min)
"""
import math
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
sys.path[:0] = [os.path.join(ROOT, 'src', p) for p in ('asv_control', 'asv_guidance', 'asv_sim')]

from asv_control.core.dp import Config  # noqa: E402
from asv_sim.core.boat_model import Hull, Sea  # noqa: E402
from asv_sim.core.closed_loop import lf, simulate, square  # noqa: E402


def metrics(r, mask):
    he = r.heading_err()
    he_lf = lf(he, 0.02)
    end = r.done_t if r.done_t == r.done_t else 1e9
    m = mask & (r.t > 5) & (r.t < end)
    chg = np.where(np.diff(r.seg) != 0)[0]
    corner = max([np.max(np.abs(he[i:i + 300])) for i in chg] or [0.0])
    return dict(raw=np.degrees(np.sqrt(np.mean(he[m] ** 2))), lf=np.degrees(np.sqrt(np.mean(he_lf[m] ** 2))),
                lf_max=np.degrees(np.max(np.abs(he_lf[m]))), corner=np.degrees(corner),
                xt=float(np.sqrt(np.mean(r.xt[(r.t > 5) & (r.t < end)] ** 2))), time=r.done_t)


def replanning(lock, seed, hull=None):
    """60 m transit; a planner re-plans every 0.5 s from the boat's position, its goal jittering
    0.3 m sideways (far buoy estimates move): what the passage planner (A-19) will do."""
    rng = np.random.default_rng(seed)
    nxt = {'t': 0.5}

    def goal(gen, boat):
        gen.follow([(60.0, 0.0)], start=tuple(boat.p), speed=0.8, heading_lock=lock)

    def replan(gen, boat, t):
        if t >= nxt['t'] and gen.mode == 'FOLLOW':
            nxt['t'] += 0.5
            gen.follow([(60.0, 0.3 * rng.standard_normal())], start=tuple(boat.p), speed=0.8,
                       heading_lock=lock, keep_lock=True)
    return simulate(goal, 80, sea=Sea(hs=0.3, yaw_moment=3.0, seed=seed), hull=hull, replan=replan)


def main():
    mm = Hull(m_rb=(30.0, 30.0, 5.0), f_fwd=38.0, f_rev=30.0, delay_s=0.12)
    print('Table 1: re-planned straight transit (mean of 2 seeds)')
    print('| Case | Variant | heading std (deg) | LF heading std (deg) | yaw-rate RMS (deg/s) | heading ref travel (deg) | cross-track RMS (m) | time locked |')
    print('| --- | --- | --- | --- | --- | --- | --- | --- |')
    for label, hull in (('nominal', None), ('model mismatch', mm)):
        for lock in (False, True):
            ms = []
            for seed in (3, 4):
                r = replanning(lock, seed, hull)
                end = r.done_t if r.done_t == r.done_t else 1e9
                m = (r.t > 10) & (r.t < end)
                yr = np.diff(r.psi[m]) / 0.02
                ms.append(dict(std=np.degrees(np.std(r.psi[m])), lf=np.degrees(np.std(lf(r.psi[m], 0.02))),
                               yr=np.degrees(np.sqrt(np.mean(yr ** 2))),
                               travel=np.degrees(np.sum(np.abs(np.diff(r.psi_ref[m])))),
                               xt=float(np.sqrt(np.mean(r.y[m] ** 2))), locked=100 * np.mean(r.lock[m] == 1)))
            a = {k: float(np.mean([x[k] for x in ms])) for k in ms[0]}
            print(f"| {label} | {'lock' if lock else 'no lock'} | {a['std']:.2f} | {a['lf']:.2f} | {a['yr']:.1f} | "
                  f"{a['travel']:.0f} | {a['xt']:.3f} | {a['locked']:.0f} % |")
    print()
    print('Table 2: 30 m square, heading gains (mean of 2 seeds, straight-leg periods)')
    print('| Case | Variant | LF heading error RMS (deg) | LF max (deg) | raw RMS (deg) | corner max (deg) | cross-track RMS (m) |')
    print('| --- | --- | --- | --- | --- | --- | --- |')
    for label, hull, hs in (('nominal, Hs 0.3 m', None, 0.3), ('nominal, Hs 0.5 m', None, 0.5),
                            ('model mismatch, Hs 0.3 m', mm, 0.3)):
        rows = {}
        for seed in (3, 4):
            def run(lock, cfg):
                return simulate(square(30, 0.8, lock), 200, sea=Sea(hs=hs, yaw_moment=3.0, seed=seed),
                                hull=hull, ctl_cfg=cfg)
            L = run(True, Config())
            mask = L.lock == 1
            for name, r in (('old gains (kpsi 1.5, kr 4), no lock', run(False, Config(kpsi=1.5, kr=4.0))),
                            ('new gains (kpsi 2.4, kr 5), no lock', run(False, Config())),
                            ('new gains, lock', L),
                            ('new gains, lock + integral (ki 2)', run(True, Config(lock_ki=2.0)))):
                rows.setdefault(name, []).append(metrics(r, mask))
        for name, ms in rows.items():
            m = {k: float(np.mean([x[k] for x in ms])) for k in ms[0]}
            print(f"| {label} | {name} | {m['lf']:.2f} | {m['lf_max']:.2f} | {m['raw']:.2f} | {m['corner']:.1f} | "
                  f"{m['xt']:.3f} |")


if __name__ == '__main__':
    main()
