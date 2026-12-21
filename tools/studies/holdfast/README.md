# Hold-Fast study (F-01): how still can the boat hold in wind chop?

From the mission-mastery chat, 2026-12-19 (Project doc `claude/mission-mastery-brainstorm.md`,
section 8.1). Run: `python3 holdfast_sim.py` (~25 s). All numbers GUESS until system ID
(T-401) and venue waves (Q-001).

Model: 1 DOF, 36 kg with added mass, JONSWAP chop (Tp 1.5 s), 15-20 N steady push, thrust
delayed 0.10 s + lagged 0.08 s, limited to 130 N, thrust map 10 % optimistic, 50 Hz sensors
with 2 cm position noise (a landmark-quality reference). Medians of 3 seeds.

| Hs | Controller | Wave-band RMS | 95 % within | Mean error | Thrust RMS |
| --- | --- | --- | --- | --- | --- |
| 0.3 m | no control (rides the water) | 5.4 cm | 11.0 cm | drifts away | 0 |
| 0.3 m | **A mean-lock** (wave filter + disturbance observer + integral) | 5.3 cm | 14.5 cm | 1.4 cm | 16 N |
| 0.3 m | E stiffer mean-lock (2x bandwidth) | 10.1 cm | 18.6 cm | 0.2 cm | 17 N |
| 0.3 m | B brute lock (stiff PD on raw position) | 9.3 cm | 22.7 cm | 6.1 cm | 67 N |
| 0.3 m | C predicted wave feed-forward (AR on own accelerometer) | 9.3 cm | 21.8 cm | 1.1 cm | 24 N |
| 0.3 m | D perfect wave prediction (ceiling) | 0.9 cm | 8.4 cm | 1.3 cm | 36 N |

Reading: the wave jiggle is small; lock the mean, ride the jiggle (fighting each wave with
0.18 s of actuator delay doubles the motion and quadruples thrust); a true lock needs
prediction, which the own accelerometer cannot provide (own thrust contaminates it) but heave,
pitch and roll might (X-07, F-02); the reference decides the lock (GNSS ~0.15 m wander vs a few
cm against a landmark, F-03). Build order for F-01: mean-lock, landmark reference, weathervane,
confidence-gated wave feed-forward, contact lock.
