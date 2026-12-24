# Study: heading lock (F-41) and heading gains

Date: 2026-12-21, rerun 2026-12-24 (unchanged by that day's fixes) · Question (Apon): *when the
heading should stay the same for more than 10 s, lock it so the boat points the right way, then
unlock and change.* Outcome: D-025, design in `src/asv_guidance` (state machine) and
`src/asv_control` (gains).

**Everything here is a model** (`asv_sim`, hull numbers GUESS until T-401). Compare rows, do not
quote absolute numbers.

```bash
python3 tools/studies/heading_lock/study.py      # ~1 min here; sources: asv_sim, asv_control, asv_guidance
```

## Cases

- **Table 1, re-planned transit:** 60 m straight at 0.8 m/s, Hs 0.3 m, yaw moment 3 N.m; a
  planner re-plans every 0.5 s from the boat's position with the goal jittering 0.3 m sideways
  (far buoy estimates move), as the passage planner will. "Model mismatch": the true hull has
  twice the yaw inertia, 25 % less thrust and a 0.12 s delay against what the controller believes.
- **Table 2, 30 m square:** fixed path, two sea states, old vs new heading gains, with and without
  the lock and its integral. Straight-leg periods only.

Table 1: re-planned straight transit (mean of 2 seeds)
| Case | Variant | heading std (deg) | LF heading std (deg) | yaw-rate RMS (deg/s) | heading ref travel (deg) | cross-track RMS (m) | time locked |
| --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | no lock | 3.80 | 1.77 | 12.3 | 167 | 0.118 | 0 % |
| nominal | lock | 3.54 | 1.71 | 9.2 | 69 | 0.131 | 91 % |
| model mismatch | no lock | 3.67 | 1.76 | 8.1 | 164 | 0.145 | 0 % |
| model mismatch | lock | 1.31 | 0.47 | 4.1 | 11 | 0.144 | 99 % |

Table 2: 30 m square, heading gains (mean of 2 seeds, straight-leg periods)
| Case | Variant | LF heading error RMS (deg) | LF max (deg) | raw RMS (deg) | corner max (deg) | cross-track RMS (m) |
| --- | --- | --- | --- | --- | --- | --- |
| nominal, Hs 0.3 m | old gains (kpsi 1.5, kr 4), no lock | 0.59 | 2.14 | 1.06 | 7.4 | 0.106 |
| nominal, Hs 0.3 m | new gains (kpsi 2.4, kr 5), no lock | 0.34 | 1.21 | 0.97 | 7.0 | 0.106 |
| nominal, Hs 0.3 m | new gains, lock | 0.35 | 1.41 | 0.95 | 6.1 | 0.097 |
| nominal, Hs 0.3 m | new gains, lock + integral (ki 2) | 0.36 | 1.41 | 0.96 | 6.1 | 0.097 |
| nominal, Hs 0.5 m | old gains (kpsi 1.5, kr 4), no lock | 0.66 | 2.27 | 1.40 | 7.1 | 0.124 |
| nominal, Hs 0.5 m | new gains (kpsi 2.4, kr 5), no lock | 0.41 | 1.27 | 1.28 | 6.4 | 0.126 |
| nominal, Hs 0.5 m | new gains, lock | 0.42 | 1.57 | 1.28 | 6.6 | 0.120 |
| nominal, Hs 0.5 m | new gains, lock + integral (ki 2) | 0.43 | 1.64 | 1.29 | 6.6 | 0.120 |
| model mismatch, Hs 0.3 m | old gains (kpsi 1.5, kr 4), no lock | 1.03 | 6.89 | 1.44 | 13.2 | 0.125 |
| model mismatch, Hs 0.3 m | new gains (kpsi 2.4, kr 5), no lock | 0.48 | 2.41 | 1.40 | 10.8 | 0.123 |
| model mismatch, Hs 0.3 m | new gains, lock | 0.54 | 3.71 | 1.24 | 10.5 | 0.110 |
| model mismatch, Hs 0.3 m | new gains, lock + integral (ki 2) | 0.55 | 3.84 | 1.26 | 10.5 | 0.110 |

## Conclusions

1. **The lock's value is under re-planning** (Table 1): heading-reference travel drops from ~165
   deg to 69 deg (nominal) and 11 deg (mismatch); yaw-rate RMS by 25-50 %. Without the lock the
   heading chases every re-plan.
2. **On a fixed path the gains matter, not the lock** (Table 2): kpsi 1.5 -> 2.4, kr 4 -> 5 nearly
   halves the low-frequency heading error. The lock and an integral add nothing; the integral
   makes the worst case slightly worse. So the lock profile is the normal one (`lock_*_scale 1.0`,
   `lock_ki 0`). One cost to watch: with the mismatched hull the locked runs have a higher
   low-frequency peak (3.7 vs 2.4 deg) for a lower raw RMS (1.24 vs 1.40 deg); the RMS stays far
   under the 3 deg target. Recheck on water once T-401 gives real hull numbers.
3. Cross-track error is unchanged by the lock: on an OmniX hull sway corrects it.
