# asv_world_model

Multi-object tracker, semantic map (gates, channel, marina), Nav2 costmap layers.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 5 | T-506..T-508 | C++ | Estimation and world |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Fuses camera and LiDAR objects into persistent tracks (frame: `map` per the architecture, or
`odom` to stay smooth through GNSS jumps; open, Q-013) and builds the course semantics the tasks need: gates, the channel, the debris field, the marina and its slips.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `tracker` | component | Body-frame camera<->LiDAR pre-association, then IMM-EKF tracks; Hungarian assignment with Mahalanobis gating; visibility-aware existence (out of view is not evidence of absence); class belief voting |
| `semantic_map` | component | Gates (red on port), channel, debris field, marina and slips with P(colour), P(occupied), digit |
| `costmap_layers` | Nav2 plugins | Tracks, channel walls, hazards, geofence |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/perception/camera_objects, /perception/lidar/objects` | vision_msgs/Detection3DArray |  |
| `/odometry/local, /tf` |  |  |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/world/tracks` | asv_interfaces/TrackedObjectArray |  |
| `/world/gates` | asv_interfaces/GateArray |  |
| `/world/channel, /world/debris_field, /world/marina` | asv_interfaces |  |

## Parameters and config
- `ResetTracker` service for operational resets.

## Exit criteria

- [ ] Unit tests: association, gating, existence through occlusion, IMM mode switching
- [ ] Replay: gates and slips match labelled truth in ten runs

## Notes
- Messages already specified in the architecture (Custom interfaces section).

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-506..T-508)
