# Study: station keeping and path holding in waves

Date: 2026-11-27 · Question (Apon): *what should the stable node rely on, GNSS coordinates or
what, so the boat holds position and heading in heavy waves and comes back to its path after
a hand push?* · Outcome: decision C-008 in `PROJECT_MEMORY.md`, design in `src/asv_control`.

**Everything here is a model.** Hull mass, added mass and drag are GUESS values until system
identification (Phase 4); sensor noise follows the UM982 and VN-200 datasheets; the GNSS
position error is ASSUMED to wander as a Gauss-Markov process (0.8 m, 5 min). Log a static
UM982 for 30 minutes and replace those two numbers before trusting absolute figures. The
comparisons between controllers are the result, not the absolute numbers.

## What was compared

| Variant | Relies on |
| --- | --- |
| `gps_pid` | PID on raw GNSS coordinates, derivative from differenced positions |
| `gps_doppler` | PID on raw GNSS coordinates, damping from GNSS Doppler velocity |
| `fused` | Kalman filter of IMU + Doppler + GNSS with a GNSS-bias state; cascade position -> velocity -> force; accelerometer disturbance observer; no wave filter |
| `full` | `fused` + model-based wave filter (controller acts on low-frequency motion only) |
| `landmark` | `full`, position measured relative to a fixed landmark by LiDAR |

Boat: 3-DOF, 4 x T200 OmniX (51 N forward, 40 N reverse each, 60 ms delay, 80 ms motor lag),
100 Hz. Scenarios: **hold** = 3 min station keeping, a 40 N push for 2 s at t = 60 s, GNSS
position jumps 0.6 m at t = 120 s; **path** = 40 m line at 1 m/s, push at t = 20 s. Waves:
moderate Hs 0.3 m / Tp 1.6 s, heavy Hs 0.5 m / Tp 2.0 s (Pierson-Moskowitz).

## Results (medians of 3 seeds; moderate / heavy waves)

| Variant | Slow wander (2-s avg) | Shift after 0.6 m GNSS jump | Push peak | Thrust used | Notes |
| --- | --- | --- | --- | --- | --- |
| GNSS only | 0.45 m | 0.54 m | 0.7-0.9 m | — | heading 2.5 deg RMS; does not settle within tolerance after a push (the hold point wanders with GNSS) |
| Fused, no wave filter | 0.16 m | 0.22-0.24 m | 0.52 m | 13 / 19 % | saturates 3 % of the time in heavy waves |
| **Fused + wave filter** | **0.16 m** | **0.19-0.20 m** | 0.77-0.79 m | **10 / 13 %** | no saturation |
| Fused + landmark | **0.06 m** | **0.02 m** | — | — | absolute error 0.10-0.16 m |

Absolute error of every GNSS-based variant is 1.1-1.4 m: no controller removes GNSS bias;
only a landmark or RTK does. Path following: tracking std 0.07-0.10 m fused vs 0.15 m GNSS only.

![Hold, push and GNSS jump](fig1_hold_push_jump.png)

![Stiffness trade-off](fig2_stiffness_tradeoff.png)

The wave-filter bandwidth `sigma_LF` is the **stiffness knob**: lower uses less thrust and
never saturates, but a push deflects the boat further. Hence two presets: **SMOOTH**
(`sigma_LF 0.4`) for holding and transit in waves, **STIFF** (bypass) for docking and
precision.

## Conclusions (adopted as C-008)

1. **Do not hold on raw GNSS coordinates.** Fuse IMU acceleration, Doppler velocity and GNSS
   position; let GNSS correct only the slow part. The controller runs in `odom` so GNSS jumps
   enter through a rate-limited map->odom conversion.
2. **Disturbance observer from the accelerometer** gives the push rejection and the return.
3. **Wave filter, two presets** (above): do not fight every wave.
4. **Heading has its own loop and priority** in allocation; weathervaning off by default.
5. **Landmark-relative mode** whenever a fixed landmark is in LiDAR view (docking, holding
   near a buoy): 0.06 m wander instead of 0.16 m.
6. **Path guidance** returns to the path after a push: closest point with monotone windowed
   progress, along-track speed scaled by cross-track error, capped pull-back.

Starting gains (`CFG` in `dp_study.py`): `kp_pos 0.7, kv 1.8, kpsi 1.5, kr 4.0, dob_wc 0.8,
wf_sig_lf 0.4`. They were tuned on the GUESS model; retune after system identification.

## Reproduce

```bash
pip install numpy matplotlib
python3 dp_study.py results.npz            # moderate waves: HOLD and PATH lines per variant
python3 dp_study.py results.npz 0.5 2.0    # heavy waves
python3 sweep.py                           # heavy comparison + sigma_LF sweep -> heavy_sweep.json
python3 make_figures.py                    # fig1, fig2
```

`heavy_sweep.json` holds the single-seed (seed 7) heavy runs and the sweep used for figure 2.
