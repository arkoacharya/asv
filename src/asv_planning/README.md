# asv_planning

Side-constrained passage planner for gates and channels; Nav2 Smac config for open water.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 6 | T-601, T-602 | C++ + Nav2 config | Planning |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Plans where to go. Gates and channels have a **side** rule (red on port), which a plain
costmap planner cannot express, so Tasks 1-2 use our passage planner (C-001); open-water
transits use Nav2.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `passage_planner` | component | Side-constrained A*: graph search where ray-crossing parity enforces the side of each buoy; receding horizon replanning |
| `config/nav2_*.yaml` | Nav2 config | Costmap + Smac planner; MPPI deferred (C-003) |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/world/gates, /world/channel, /world/tracks` |  |  |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/planning/path` | nav_msgs/Path | Map frame; to the guidance setpoint bridge |

## Parameters and config
_To be defined when implemented._

## Exit criteria

- [ ] Unit tests on synthetic layouts: every gate passed with red on port; no path through a buoy pair the wrong way
- [ ] Replans inside the control period budget on the Jetson

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-601, T-602)
