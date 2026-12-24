# asv_sim

Boat simulation: a 3-DOF OmniX hull in waves (logic and wiring of control, not final gains).
Later: VRX worlds, course generator and referees.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| **implemented** (hull model, closed loop, `/sim/boat`); worlds planned | 4 (worlds: 6) | T-410 (model from T-401), T-108, T-609 | Python | Sim |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Test the controller, guidance and the feature framework without the boat. The per-sensor
simulators (`vn200_sim.py`, `fake_oak`, the Pixhawk simulator) stay in their driver packages.
**Every hull and thrust number is a GUESS until T-401**: the model proves signs, wiring and logic.

## Nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `core/boat_model.py` | core | Hull (mass, added mass, linear + quadratic drag), T200 thrust curve (fwd 51 N, rev 40 N, deadband, expo), OmniX layout by corner, waves (the hull rides the orbital motion), current, wind, gusts, yaw moment, hand pushes; noisy odometry and IMU |
| `core/closed_loop.py` | core | `Loop`: boat + guidance core + controller core stepped one plant step at a time at the nodes' rates (plant 100 Hz, control 50 Hz); `simulate()` runs it flat out with pushes, re-plans and odometry errors (GNSS jump, heading hand-over); the console's laptop simulator steps it against the wall clock (T-413) |
| `ros/boat_sim_node.py` | node `/sim/boat` | Subscribes `/control/command` (neutral if stale > 0.5 s or shadow) and `/sim/push`; publishes `/odometry/local`, `/sim/boat/imu`, `/sim/truth` |

Under profile `sim` the registry lets `/sim/boat` stand in for `localization`, `actuator_gate`
and `autopilot_link` (`sim_nodes`, `sim_status`). The mixer goes through
`asv_control/core/omnix.py`: the firmware's OmniX table and the one sign conversion (C-021).

```bash
ros2 launch asv_bringup sim.launch.py console:=false
ros2 topic pub --once /sim/push geometry_msgs/msg/Vector3 "{x: 40.0, y: 0.0, z: 0.0}"   # N, N, N.m for 2 s
# or the push pad in the console's Hold view (a longer push is the same push repeated each second)
```

## Design decisions

**Own 3-DOF model now, VRX later.** VRX/Gazebo gives better waves and sensors but is a heavy
dependency that the sandbox and CI cannot install (E-001), and its default hull has no OmniX.
A 3-DOF model in numpy runs a 60 s case in under a second, so every test runs in CI. VRX stays
the plan for perception and course tests (T-108).

**Thrusters by corner.** The study, this model and the Pixhawk simulator used three motor orders
(PLAN.md conflicts 1-3). The model now names thrusters by corner and mixes through the firmware
table; one test checks each command axis moves the hull the right way.

## Tests

`test/test_closed_loop.py` (18): each axis moves the hull the right way; free drift follows the
current; hold in waves meets 0.3 m / 3 deg and locks at 10 s; 40 N push recovered; a yaw push
breaks and relocks the lock; each hold alone; an odometry jump moves the boat gently; a heading
hand-over ramp keeps the lock; a 150 N shove leaves the 1 m margin and is back in ~5 s; a push
stronger than the thrust is reported overpowered and re-anchored, or with no return limit comes
back at the return speed; transit speed equals the commanded speed with a mismatched hull (E-033);
a 20 m square gives the exact lock sequence within 0.3 m; the lock steadies the heading under
re-planning. Pushes take an optional duration: `pushes=[(t, fx, fy, n, duration_s)]`. Margins: over 6 seeds hold 0.11-0.15 m and 0.5-0.8 deg,
square 0.11-0.14 m.

## Exit criteria

- [x] Closed loop with the controller and guidance cores (2026-12-24)
- [ ] Hull numbers from system identification (T-401 -> T-410)
- [ ] ArduPilot SITL with this hull over JSON (firmware in the loop, PLAN.md feature 4)
- [ ] `sim:=true` runs the full stack on a generated course; a referee scores Task 1

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (T-108, T-410, T-609, C-021)
