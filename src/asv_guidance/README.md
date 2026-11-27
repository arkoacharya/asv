# asv_guidance

Reference generator (hold, path, orbit, loop), map->odom setpoint bridge, landmark-relative pose.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 4 | T-407..T-409 | C++ | Control |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Turns what a skill wants (hold here, follow this path, orbit that buoy, dock in that slip)
into a smooth moving reference for `asv_control`, in the odom frame.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `reference_generator` | core + component | Hold; path following = closest point with **monotone windowed progress**, along-track speed scaled by cross-track error, **capped pull-back** after a push; orbit; speed loop; heading modes (fixed, path tangent, face point) |
| `setpoint_bridge` | core + component | Map-frame goals -> odom-frame references through a **rate-limited** map->odom conversion |
| `landmark_relative` | component | Pose relative to a LiDAR landmark (slip, dock, buoy) for landmark-relative mode (study: 0.06 m wander); was `slip_relative_estimator` |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/odometry/local, /tf` |  |  |
| `/perception/lidar/lines, /world/marina` |  | Landmark-relative mode |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/control/reference` | asv_interfaces/Reference | Pose, velocity, acceleration, heading mode, wave-filter preset |

## Parameters and config
- Path speed, pull-back cap, window length, rate limits: declared parameters.

## Exit criteria

- [ ] Unit tests: progress never runs backwards; pull-back capped; bridge continuity across a map->odom jump
- [ ] Sim: push mid-path returns to the path without backtracking

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-407..T-409)
