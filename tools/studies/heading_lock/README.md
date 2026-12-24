# Study: heading lock (F-41) and heading gains

Date: 2026-12-21; rerun 2026-12-24 after E-033 (the controller ran transits 20-30 % fast; these are the corrected numbers) · Question (Apon): *when the
heading should stay the same for more than 10 s, lock it so the boat points the right way, then
unlock and change.* Outcome: D-025, design in `src/asv_guidance` (state machine) and
`src/asv_control` (gains).

**Everything here is a model** (`asv_sim`, hull numbers GUESS until T-401). Compare rows, do not
quote absolute numbers.

```bash
python3 tools/studies/heading_lock/study.py      # ~1 min here; sources: asv_sim, asv_control, asv_guidance
```

## Cases

- **Table 1: re-planned straight transit (mean of 2 seeds)
| Case | Variant | heading std (deg) | LF heading std (deg) | yaw-rate RMS (deg/s) | heading ref travel (deg) | cross-track RMS (m) | time locked |
| --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | no lock | 3.06 | 1.29 | 10.3 | 191 | 0.133 | 0 % |
| nominal | lock | 1.46 | 0.73 | 5.7 | 13 | 0.136 | 97 % |
| model mismatch | no lock | 3.17 | 1.65 | 7.3 | 187 | 0.191 | 0 % |
| model mismatch | lock | 1.33 | 0.61 | 3.6 | 9 | 0.198 | 99 % |

Table 2: 30 m square, heading gains (mean of 2 seeds, straight-leg periods)
| Case | Variant | LF heading error RMS (deg) | LF max (deg) | raw RMS (deg) | corner max (deg) | cross-track RMS (m) |
| --- | --- | --- | --- | --- | --- | --- |
| nominal, Hs 0.3 m | old gains (kpsi 1.5, kr 4), no lock | 0.71 | 3.51 | 1.15 | 8.7 | 0.087 |
| nominal, Hs 0.3 m | new gains (kpsi 2.4, kr 5), no lock | 0.39 | 1.28 | 1.03 | 7.8 | 0.085 |
| nominal, Hs 0.3 m | new gains, lock | 0.43 | 2.15 | 1.01 | 6.3 | 0.085 |
| nominal, Hs 0.3 m | new gains, lock + integral (ki 2) | 0.44 | 2.21 | 1.03 | 6.3 | 0.085 |
| nominal, Hs 0.5 m | old gains (kpsi 1.5, kr 4), no lock | 0.81 | 2.70 | 1.51 | 8.1 | 0.107 |
| nominal, Hs 0.5 m | new gains (kpsi 2.4, kr 5), no lock | 0.47 | 1.36 | 1.40 | 8.1 | 0.104 |
| nominal, Hs 0.5 m | new gains, lock | 0.48 | 1.54 | 1.40 | 6.2 | 0.103 |
| nominal, Hs 0.5 m | new gains, lock + integral (ki 2) | 0.49 | 1.59 | 1.42 | 6.2 | 0.103 |
| model mismatch, Hs 0.3 m | old gains (kpsi 1.5, kr 4), no lock | 1.20 | 8.90 | 1.56 | 15.0 | 0.101 |
| model mismatch, Hs 0.3 m | new gains (kpsi 2.4, kr 5), no lock | 0.54 | 3.15 | 1.27 | 10.9 | 0.102 |
| model mismatch, Hs 0.3 m | new gains, lock | 0.57 | 4.05 | 1.18 | 12.8 | 0.100 |
| model mismatch, Hs 0.3 m | new gains, lock + integral (ki 2) | 0.57 | 4.07 | 1.20 | 12.9 | 0.100 |

## Conclusions

1. **The lock's value is under re-planning** (Table 1): heading-reference travel drops from ~190
   deg to 13 deg (nominal) and 9 deg (mismatch); yaw-rate RMS by 45-50 %, heading std by half.
   Without the lock the heading chases every re-plan.
2. **On a fixed path the gains matter, not the lock** (Table 2): kpsi 1.5 -> 2.4, kr 4 -> 5 nearly
   halves the low-frequency heading error. The lock and an integral add nothing; the integral
   makes the worst case slightly worse. So the lock profile is the normal one (`lock_*_scale 1.0`,
   `lock_ki 0`). One cost to watch: the locked runs have a higher low-frequency peak (2.2 vs 1.3
   deg nominal, 4.1 vs 3.2 deg mismatched) for a slightly lower raw RMS and, nominally, better
   corners (6.3 vs 7.8 deg); every RMS stays far under the 3 deg target. Recheck on water once
   T-401 gives real hull numbers.
3. Cross-track error is unchanged by the lock: on an OmniX hull sway corrects it.
