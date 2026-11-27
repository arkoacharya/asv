# asv_skills

Task skills as ROS 2 action servers, one module per skill.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 6 | T-603..T-608 | Python | Mission |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Each competition behaviour is one action server with feedback (for Groot2 and logs). Skills
use the world model, planner and guidance; they never talk to the actuators.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `PassGates` | action server | Task 1: entry and exit gates |
| `TransitChannel, SurveyField, Orbit` | action servers | Task 2: channel, debris survey, beacon orbits |
| `SpeedLoop` | action server | Task 3: speed run around the marker |
| `Dock` | action server | Task 5: marina, slip choice, enter, hold, leave |
| `StationKeep` | action server | Hold position (wave filter preset chosen by the caller) |

## Interfaces (planned)

Subscribes:

_None yet._

Publishes:

_None yet._

## Parameters and config
- Action definitions live in `asv_interfaces` (architecture: Custom interfaces).

## Exit criteria

- [ ] Each skill passes in simulation with randomized layouts, then on a mock course on water

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-603..T-608)
