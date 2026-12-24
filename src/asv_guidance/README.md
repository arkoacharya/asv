# asv_guidance

Reference generator: position and/or heading hold with a margin, path following with automatic
heading lock (F-41), and auto-hold (T-412): station keeping whenever the boat should be still.
Later: orbit, map -> odom setpoint bridge (T-408), landmark-relative pose (T-409).

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| **sim-verified** (`reference_generator`, `auto_hold`); bridge and landmark mode planned | 4 | T-407, F-41, T-412; T-408, T-409 | Python (D-023) | Control |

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
| `core/auto_hold.py` `AutoHoldPolicy` | core | When to take station keeping and when to step aside (T-412) |
| `ros/auto_hold_node.py` | lifecycle node `/guidance/auto_hold`, boot feature, 5 Hz | Runs the policy: leases `station_keep` as holder `auto_hold`, sends the hold, yields to tasks; `~/enable` service; `/guidance/auto_hold/status` |
| `ros/task_cli.py` | `ros2 run asv_guidance task ...` | Runs a hold or a path as a task would: leases the skill, sends the goal, prints lock and margin changes, releases; switches auto-hold |

```bash
ros2 run asv_guidance task hold --duration 60                    # position and heading, 1 m margin
ros2 run asv_guidance task hold --margin 0.5                      # tighter margin
ros2 run asv_guidance task auto-hold status                       # on | off: the manual switch
ros2 run asv_guidance task hold --heading-only                    # bow held, boat drifts
ros2 run asv_guidance task hold --position-only                   # position held, bow swings
ros2 run asv_guidance task path --square 20 --speed 0.8           # exit code 0 = done
```

## Interfaces

| Interface | Type | Notes |
| --- | --- | --- |
| `/odometry/local` (sub) | nav_msgs/Odometry | goals refused without it |
| `/guidance/hold` (action) | asv_interfaces/HoldPosition | `hold_position`, `hold_heading` (at least one), `use_current` or `pose`, `heading_lock`, `margin_m`, `wave_filter`, `duration_s`; result has the farthest excursion, time outside, excursions |
| `/guidance/follow_path` (action) | asv_interfaces/FollowPath | odom waypoints, speed, `heading_lock`, `final_heading`, `hold_at_end` |
| `/control/reference` (pub) | asv_interfaces/Reference | pose, velocity feed-forward, `heading_mode`, `position_mode`, wave filter |
| `/guidance/status` (pub) | asv_interfaces/GuidanceStatus | mode, lock state and reason, segment, progress, cross-track, margin, inside, overpowered, excursions, time outside; the hold point (`target`, moved by a re-anchor), the held axes and the heading error (added 2026-12-24 for the console's Hold view, T-413) |
| `/guidance/auto_hold/status` (pub) | asv_interfaces/AutoHoldStatus | enabled, engaged, state (off, not_engaged, yielded, blocked, waiting, holding), reason |
| `/guidance/auto_hold/enable` (srv) | std_srvs/SetBool | manual on/off |

A new goal replaces the running one. Every lock change is an event (`heading_lock.locked`,
`.turning`, `.unlocked`, with the reason), and so is every margin change (`hold.left_margin`,
`.recovered`, `.overpowered`, `.regaining`, `.reanchored`).

## Station keeping: margin and auto-hold (T-412)

The ask (Apon, 24 December): select it autonomously whenever it can help, above all while station
keeping, when the boat does not move and waves push it; it should stay within a margin and recover
its position if pushed a lot. Manual selection too.

**Margin.** Every position hold has a radius (`margin_m`, default `hold_margin` 1.0 m, a TEAM
choice). Decisions use the distance low-passed over 1 s: a hull riding a 0.6 m wave orbit is not
pushed out of a 0.5 m margin (tested). Leaving the margin is `hold.left_margin`; back inside, with a
0.2 m hysteresis, is `hold.recovered` with the time outside and the farthest point. Outside and not
closing in by 0.2 m for 10 s is `hold.overpowered` (ERROR, health DEGRADED): the push is stronger
than the thrust, and the mission must decide. The window follows the peak, so a big shove that
takes long to come back from is never called overpowered while it closes in.

**Recovery.** The controller pulls back to the hold point (capped pull-back, C-008); the hold
reference limits the way back to `hold_return_speed` 0.8 m/s. The disturbance observer still cancels
the push in full, so the limit slows the return, not the fight. Measured on the hull model: a 150 N,
2 s shove (3.4 m) is back inside the margin in ~5 s; a 200 N push for 25 s (beyond reverse thrust,
GUESS) carries the boat ~50 m and is reported overpowered after 10 s.

**Return limit.** Beyond `hold_return_limit` (10 m) the boat does not drive back blind across a
course with no collision guard yet (T-205): once the push is over (the farthest distance stops
growing for 1 s), it brakes where it is for 4 s and holds there (`hold.reanchored`, ERROR); bringing
it back is the mission's and the planner's job. 0 = always return.

**Auto-hold.** A boot feature, `/guidance/auto_hold`: when it is enabled, autonomy is engaged,
odometry is fresh, and no other holder has a motion feature (hold_fast, guidance) for 1 s, it
leases `station_keep` as holder `auto_hold` and holds where the boat is. When a task takes a
motion feature, or a goal runs that is not its own (sent without a lease), it cancels its goal and
releases its lease; when the task ends it holds again where the boat then is. A task that only
looks or reports while the boat is still keeps getting the hold for free. While a task holds its
lease but has no goal running, the controller already holds the last reference pose.

| Where it applies | Who holds |
| --- | --- |
| between tasks, waiting for a start, a light or a report | auto-hold |
| a task that does not move the boat (perception, reporting) | auto-hold |
| a station-keeping task | the task (`station_keep`), with its own margin |
| end of a path | the path goal (`hold_at_end`) |
| a pilot takeover, gate released | nobody: auto-hold is "not engaged" |

**Manual.** `task hold` (a hold now, any margin), `task auto-hold on|off|status`, or the service.
On the boat auto-hold is `enabled: false` with `engage_source: topic` until the actuator gate
(T-203) publishes `/control/autonomy_engaged`; it must never take the boat while the pilot holds
the takeover switch. A transmitter switch for "hold here" and a console control are open (Q-028).

### Design decisions (T-412)

**Where the "when" lives.** Alternatives: (a) only the mission executive's trees (T-701) decide:
correct long term, but it does not exist, and every tree would have to remember every pause;
(b) the feature manager leases a default skill when idle: mixes policy into the mechanism and
the manager cannot tell "no task" from "a task that does not move"; (c) a small boot feature
that watches the leases. Chosen: (c), a safety net under (a): trees will still lease station_keep
explicitly where they need a specific margin; auto-hold covers every gap they leave.

**Low-passed distance, hysteresis, a peak-following window.** Raw distance would count wave orbits
as excursions; a fixed window would call a long, steady recovery "overpowered". Both were tested.

**Re-anchor after the push, then brake.** Re-anchoring at the first sign of distance growth fired
every few seconds during a long push and never reported "overpowered"; re-anchoring while the boat
already moved back left it overshooting by 1.8 m, because the observer keeps cancelling a push that
just ended for a few seconds (wc 0.8 rad/s). Braking 4 s with the hold point on the boat lets both
settle: clean on 8 of 8 seeds.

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
every 0.5 s, the lock cuts yaw-rate RMS by 45-50 % and heading-reference travel by ~93 %. On a
fixed square it changes little; the heading gains do that (D-025).

**Leg length.** After a 90 deg corner at 0.8 m/s a leg needs about 14 m (more in a yaw moment)
to leave 10 s once settled; a 12 m square locks only its first leg. Q-027 asks whether the 10 s
should count from the end of the turn instead.

## Tests

- `test/test_auto_hold.py` (9): engage after idle, yield and resume, never fight a lease-less goal,
  restart its own goal, never move a boat that is not engaged, disabled, no odometry, retry after a
  refusal, which holders count.
- `test/test_reference.py` (32), ideal boat; margin: out and back with stats, wave orbit is not an
  excursion, overpowered and regaining, slow and very big recoveries are not overpowered, margin per
  hold type, return limit and speed limit; and earlier: lock on long legs, never on short ones (in seconds,
  not metres), the exact LOCKED / TURNING / UNLOCKED sequence on a square, slew limit, monotone
  progress on a path that doubles back, corner tie-break, speed profile, re-plan tolerances, push
  breaks and relocks, hysteresis, each hold alone, refusals.
- Closed loop: `asv_sim/test/test_closed_loop.py`. ROS: `asv_bringup/test/sim_e2e.py` (CI).

## Exit criteria

- [x] Unit: progress never runs backwards; lock rules; each hold alone (2026-12-24)
- [x] Sim: push mid-hold recovered; square within 0.3 m with four locks (2026-12-24)
- [x] Sim: auto-hold holds at start, yields to a task and resumes, off/on; shove out of the margin and back (2026-12-24)
- [ ] Boat: auto-hold engaged from the actuator gate (T-203)
- [ ] Setpoint bridge continuity across a map -> odom jump (T-408)
- [ ] Water: shadow mode, then live

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`; features: `docs/architecture/FEATURES.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (T-407..T-409, T-412, F-41, D-025, D-026, E-031, Q-027, Q-028)
