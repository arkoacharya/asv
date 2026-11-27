#!/usr/bin/env python3
"""Figures 1 and 2 of the study. Needs heavy_sweep.json from sweep.py.

Run from this folder:  python3 make_figures.py
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dp_study as d
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
C1, C2, C3 = "#257de0", "#f47230", "#00b894"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11, "axes.edgecolor": "#b3b3b3",
                     "axes.labelcolor": INK2, "xtick.color": INK2, "ytick.color": INK2,
                     "axes.spines.top": False, "axes.spines.right": False})

# ---- figure 1: what the boat does when pushed and when GNSS jumps (heavy waves)
series = [("gps_doppler", "GNSS coordinates only", C2, "GNSS only"),
          ("full", "Fused (IMU + Doppler + GNSS)", C1, "Fused"),
          ("landmark", "Fused, LiDAR landmark in view", C3, "Fused +\nlandmark")]
fig, ax = plt.subplots(figsize=(9.6, 4.6), dpi=150)
for kind, label, col, short in series:
    lg = d.simulate(kind, "hold", hs=0.5, tp=2.0)
    t = lg["t"]
    x2, y2 = d.moving_avg(lg["x"], 2.0), d.moving_avg(lg["y"], 2.0)
    pre = (t > 40) & (t < 60)
    dist = np.hypot(x2 - x2[pre].mean(), y2 - y2[pre].mean())
    m = (t >= 35) & (t <= 170)
    ax.plot(t[m], dist[m], color=col, lw=2, label=label, solid_capstyle="round")
    ax.text(172, dist[m][-1], short, color=INK, fontsize=10, va="center")
for tx, txt in ((60, "40 N push for 2 s"), (120, "GNSS jumps 0.6 m")):
    ax.axvline(tx, color="#999999", lw=1, ls=(0, (4, 4)))
    ax.text(tx + 1.2, 1.78, txt, color=INK2, fontsize=10, va="top")
ax.set_xlim(35, 170); ax.set_ylim(0, 1.8)
ax.set_xlabel("Time (s)")
ax.set_ylabel("Distance from hold point (m)\n2-s average, waves removed")
ax.grid(axis="y", color=GRID, lw=1); ax.set_axisbelow(True)
ax.set_title("Holding on raw GNSS drifts with GNSS error; fusion cuts it, a landmark removes it",
             loc="left", color=INK, fontsize=12.5, pad=12)
ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.9), frameon=False, fontsize=10, labelcolor=INK)
fig.subplots_adjust(right=0.86, left=0.11, bottom=0.13, top=0.88)
fig.savefig("fig1_hold_push_jump.png")

# ---- figure 2: the stiffness knob (wave-filter bandwidth): thrust vs push deflection
sw = json.load(open("heavy_sweep.json"))["sweep"]
fig, ax = plt.subplots(figsize=(9.6, 4.6), dpi=150)
keep = (None, 0.4, 0.25, 0.15, 0.1)
for key, label, col in (("0.3", "Moderate waves (Hs 0.3 m)", C1), ("0.5", "Heavy waves (Hs 0.5 m)", C2)):
    rows = [r for r in sw[key] if r["sig_lf"] in keep]
    rows.sort(key=lambda r: r["thrust_pct"])
    xs = [r["thrust_pct"] for r in rows]; ys = [r["push_peak_m"] for r in rows]
    ax.plot(xs, ys, color=col, lw=2, marker="o", ms=8, mec="white", mew=2, label=label)
    for r in rows:
        tag = "no wave filter" if r["sig_lf"] is None else f"{r['sig_lf']}"
        if r["sig_lf"] is None and r["sat_pct"] > 1:
            tag += f"\n(saturated {r['sat_pct']:.0f}% of time)"
        ax.annotate(tag, (r["thrust_pct"], r["push_peak_m"]), textcoords="offset points",
                    xytext=(8, 6), fontsize=9.5, color=INK2)
ax.set_xlabel("Average thrust used (% of maximum)")
ax.set_ylabel("Peak deflection from a\n40 N, 2 s push (m)")
ax.set_xlim(7, 23); ax.set_ylim(0.3, 1.15)
ax.grid(color=GRID, lw=1); ax.set_axisbelow(True)
ax.set_title("Wave-filter bandwidth trades thrust for stiffness (point labels: filter bandwidth)",
             loc="left", color=INK, fontsize=12.5, pad=12)
ax.legend(loc="upper right", frameon=False, fontsize=10, labelcolor=INK)
fig.subplots_adjust(left=0.11, right=0.97, bottom=0.13, top=0.88)
fig.savefig("fig2_stiffness_tradeoff.png")
print("ok")
