#!/usr/bin/env python3
"""Heavy-wave comparison and wave-filter bandwidth sweep -> heavy_sweep.json (+ heavy_*.npz).

Run from this folder:  python3 sweep.py      (a few minutes)
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dp_study as d
import numpy as np
out = {"heavy": {}, "sweep": {}}
base = dict(d.CFG)
for kd in ["gps_pid", "gps_doppler", "fused", "full", "landmark"]:
    lg = d.simulate(kd, "hold", hs=0.5, tp=2.0)
    m = d.metrics_hold(lg); out["heavy"][kd] = m
    np.savez(f"heavy_{kd}.npz", **lg)
    print("HEAVY", kd, {k: round(v, 3) for k, v in m.items()})
for hs, tp in ((0.3, 1.6), (0.5, 2.0)):
    rows = []
    for sl in (None, 1.2, 0.7, 0.4, 0.25, 0.15, 0.1):
        d.CFG.clear(); d.CFG.update(base)
        kind = "fused" if sl is None else "full"
        if sl is not None: d.CFG["wf_sig_lf"] = sl
        m = d.metrics_hold(d.simulate(kind, "hold", hs=hs, tp=tp))
        rows.append({"sig_lf": sl, **m})
        print("SWEEP", hs, sl, round(m["thrust_pct"], 2), round(m["sat_pct"], 2), round(m["push_peak_m"], 3), round(m["push_return_s"], 2), round(m["wave_motion_std_m"], 3))
    out["sweep"][str(hs)] = rows
json.dump(out, open("heavy_sweep.json", "w"), indent=1)
