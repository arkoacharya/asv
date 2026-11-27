# asv_sim

Gazebo Harmonic worlds (VRX-based), boat model, course generator, simulation referees.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 1+ (grows every phase) | T-108, T-410, T-609 | Gazebo Harmonic worlds, Python tools | Simulation only |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Full-stack simulation for logic and control structure (final gains come from water). The
per-sensor simulators (`vn200_sim.py`, `fake_oak`) stay in their driver packages; this
package holds the worlds, the boat model and the course generator.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `worlds/` | SDF | VRX wave, wind and buoyancy models; RoboBoat-like courses |
| `course_generator` | tool | Randomized buoy positions, beacon colours, slip states |
| `referees` | nodes | Score a run automatically: gates passed on the right side, collisions, time (rx26 rule, C-007) |

## Interfaces (planned)

Subscribes:

_None yet._

Publishes:

_None yet._

## Parameters and config
- Boat model numbers come from system identification (tagged values).

## Exit criteria

- [ ] `sim:=true` runs the full stack on a generated course; referee scores Task 1

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-108, T-410, T-609)
