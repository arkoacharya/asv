# asv_guidance

Reference generator: position and/or heading hold, path following with automatic heading lock (F-41).
Later: orbit, map -> odom setpoint bridge (T-408), landmark-relative pose (T-409).

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| **sim-verified** (`reference_generator`); bridge and landmark mode planned | 4 | T-407, F-41; T-408, T-409 | Python (D-023) | Control |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Turns what a skill wants (hold here, follow this path) into a smooth moving reference for
`asv_control`, in the odom frame. Registry feature `guidance` (requires `hold_fast`); skills
`station_keep` and `transit` lease it.

## Nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `core/reference.py` `ReferenceGenerator` | core | Hold; path following: closest point with **monotone windowed progress**, speed profile (braking, corners, cross-track), heading slew at corners, the heading-lock state machine |
| `ros/reference_generator_node.py` | lifecycle node `/guidance/reference_generator` | Actions `/guidance/hold` (HoldPosition) and `/guidance/follow_path` (FollowPath); `/control/reference` 50 Hz, `/guidance/status` 10 Hz; events on `/system/events` |
| `ros/task_cli.py` | `ros2 run asv_guidance task ...` | Runs a hold or a path as a task would: leases the skill, sends the goal, prints lock changes, releases |

```bash
ros2 run asv_guidance task hold --duration 60                    # position and heading
ros2 run asv_guidance task hold --heading-only                    # bow held, boat drifts
ros2 run asv_guidance task hold --position-only                   # position held, bow swings
ros2 run asv_guidance task path --square 20 --speed 0.8           # exit code 0 = done
```

## Interfaces

| Interface | Type | Notes |
| --- | --- | --- |
| `/odometry/local` (sub) | nav_msgs/Odometry | goals refused without it |
| `/guidance/hold` (action) | asv_interfaces/HoldPosition | `hold_position`, `hold_heading` (at least one), `use_current` or `pose`, `heading_lock`, `wave_filter`, `duration_s` |
| `/guidance/follow_path` (action) | asv_interfaces/FollowPath | odom waypoints, speed, `heading_lock`, `final_heading`, `hold_at_end` |
| `/control/reference` (pub) | asv_interfaces/Reference | pose, velocity feed-forward, `heading_mode`, `position_mode`, wave filter |
| `/guidance/status` (pub) | asv_interfaces/GuidanceStatus | mode, lock state and reason, segment, progress, cross-track |

A new goal replaces the running one. Every lock change is an event (`heading_lock.locked`,
`.turning`, `.unlocked`, with the reason).

## Heading lock (F-41)

The ask (Apon, 21 December): when the heading should stay the same for a long time (> 10 s), lock
it so the boat points the right way; unlock to change it.

| State | Entered when | Reference |
| --- | --- | --- |
| UNLOCKED | start; after a turn; pushed; disabled | leg bearing, slewed at 25 deg/s at corners |
| LOCKED | **path:** the rest of the leg lasts >= 10 s at the planned speed (decided from the plan) and the boat has settled (1 s low-pass of error < 5 deg and yaw rate < 4 deg/s, for 1 s). **Hold:** 10 s of history inside the history band (8 deg, 8 deg/s) and settled at the end | frozen; no yaw-rate feed-forward |
| TURNING | locked and the corner is closer in time than half the turn plus 1 s | slews to the next bearing, centred on the corner |

- **Pushed:** filtered error > 12 deg for 1 s -> UNLOCKED, relocks after settling again.
- **Re-plans** (`keep_lock`): the lock survives a new leg within 3 deg, or one reachable by side-
  stepping at most 1 m (up to 30 deg); otherwise it drops with an event and the heading slews.
- A hold lock carries into `hold_at_end` when the final heading is the leg's.

### Design decisions

**Decide from the plan, not from history, on paths.** Alternative: lock after 10 s of constant
heading, as in a hold. Rejected: on a 25 s leg the boat would spend 10 s unlocked, and short legs
would lock just before their corner. The plan says how long the heading will last.

**Hysteresis for the hold history (D-025).** Measured at Hs 0.3 m with a 3 N.m yaw moment, the
filtered error and rate peak at 4.8 deg and 4.7 deg/s, just at the settle band; one wave spike
restarted 10 s of history, and the ROS end-to-end run missed its lock once in three. Alternatives:
widen the settle band (rejected: a lock could engage on a boat not settled) or keep the tight band
for the moment of locking and a wider band (8 deg, 8 deg/s) for the history. With hysteresis 16 of
16 seeds lock at 10.0 s, at Hs 0.3 and 0.5 m.

**Corner tie-break (E-031).** When the boat is exactly on a corner both legs are equally close.
The earlier leg used to win, so the velocity feed-forward pointed past the corner and progress
stalled there. The later leg now wins ties (progress only moves forward anyway).

**What the lock is for.** The study (`tools/studies/heading_lock/`): under a planner that re-plans
every 0.5 s, the lock cuts yaw-rate RMS by 25-50 % and heading-reference travel by 60-90 %. On a
fixed square it changes little; the heading gains do that (D-025).

**Leg length.** After a 90 deg corner at 0.8 m/s a leg needs about 14 m (more in a yaw moment)
to leave 10 s once settled; a 12 m square locks only its first leg. Q-027 asks whether the 10 s
should count from the end of the turn instead.

## Tests

- `test/test_reference.py` (23), ideal boat: lock on long legs, never on short ones (in seconds,
  not metres), the exact LOCKED / TURNING / UNLOCKED sequence on a square, slew limit, monotone
  progress on a path that doubles back, corner tie-break, speed profile, re-plan tolerances, push
  breaks and relocks, hysteresis, each hold alone, refusals.
- Closed loop: `asv_sim/test/test_closed_loop.py`. ROS: `asv_bringup/test/sim_e2e.py` (CI).

## Exit criteria

- [x] Unit: progress never runs backwards; lock rules; each hold alone (2026-12-24)
- [x] Sim: push mid-hold recovered; square within 0.3 m with four locks (2026-12-24)
- [ ] Setpoint bridge continuity across a map -> odom jump (T-408)
- [ ] Water: shadow mode, then live

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`; features: `docs/architecture/FEATURES.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (T-407..T-409, F-41, D-025, E-031, Q-027)
