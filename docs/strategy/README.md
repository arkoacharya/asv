# Competition strategy and planning documents

The long planning documents live in the claude.ai Project "RoboBoat" (Project docs, names
below), written by planning chats in Nov-Dec 2026. This page is their map in the repo: what
each holds, what is **decided** (recorded in `PROJECT_MEMORY.md` with an ID) and what is still a
**proposal** waiting for Apon. When a proposal is accepted, record it as a D-/C- entry and update
this page.

| Project doc | Written | Holds | Status |
| --- | --- | --- | --- |
| `claude/handbook-analysis.md` | 2026-12-19 | Every page of the 2026 handbook; 2027 primer differences; scoring, weight cliffs, qualification; rules that constrain software (R-01..R-06); errata; questions for TeamTime #2 | reference |
| `claude/mission-plan.md` | 2026-11-29 | Camera-only plans for 2026 Run A (gates + channel), B (speed run), C (docking); pixel and range-error tables; rules R1-R5; experiments E1-E5 | proposal (section 12 lists decisions to record) |
| `claude/mission-mastery-brainstorm.md` | 2026-12-19 | Every method for the buoy field (A-nn), speed run (B-nn), docking (C-nn); feature catalogue F-01..F-40; Hold-Fast study; system-of-systems authority layers; 61-day plan; experiments X-01..X-12 | ideas; the F-catalogue is now `asv_bringup/config/features.yaml` |
| `claude/finals-strategy.md` | 2026-12-19 | How to reach the 2027 finals: 2026 funnel (37 -> 13 -> 6, line ~580-600 points); task choice; Proof of Readiness; Bank/Build/Max runs; week-by-week build order | proposal (Q-023) |
| `claude/feature-integration.md` | 2026-12-19 | Architecture review of the repo; platform work P-01..P-08; feature menu by layer | accepted: P-01..P-07 = T-007..T-012, D-022 |
| `claude/synthetic-data.md` | 2026-12-20 | Synthetic detector training data (F-18): Blender sprites pasted on real water frames with Fresnel reflections; kit of 6 scripts | built in its chat; kit not in the repo yet (Q-025) |

## The 2027 picture in five lines (from the documents above; check after 14 Jan 2027)

1. RoboBoat 2027: **18-23 Feb 2027**, Nathan Benderson Park (a rowing lake: wind chop).
   Submission deadline **13 Jan 2027**; TeamTime #2 (scoring) **14 Jan 2027**.
2. 2027 tasks differ from 2026: T1 Safe Passage (green to port, red to starboard, colours may
   change), T2 Emergency Response Sprint, T3 Navigate the Marina (+ fire), T4 Delivery Run,
   T5 Dynamic Response (RoboCommand rally). Mission badges = T1 + T3 + T5.
3. A **Proof of Readiness** video (autonomous pass through two gate pairs, no strikes, safety
   systems) decides whether the boat may deploy: the first wall.
4. Proposed focus (finals-strategy): T1 core+advanced, T5 core, T3 core+fire (needs a pump),
   T2 core; bank a clean run first.
5. New architecture needs: inbound tasking with preempt/resume (F-24, F-25), colour beliefs that
   can flip (F-16), acoustic localization (out of scope for now).
