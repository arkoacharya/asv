# asv_safety

Collision guard, geofence, supervisor with degraded modes decided in advance.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 2 | T-204..T-206 | C++ | Safety (isolated) |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Software safety layers above the hardware e-stop (D-015). Runs in its own process so it
survives a crash anywhere else. Layers: hardware e-stop -> ArduPilot override timeout ->
actuator gate -> collision guard -> geofence -> supervisor.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `collision_guard` | component | LiDAR obstacles (stereo depth if the LiDAR fails) inside a zone along the commanded motion -> slow / stop |
| `geofence` | component | Course polygon from `asv_bringup/config/course/`; hold at the boundary |
| `supervisor` | component | Aggregates health (localization, sensors, control, comms, safety MCU) and selects the degraded mode decided in advance |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/perception/lidar/obstacles` | sensor_msgs/PointCloud2 |  |
| `/localization/health, /safety_mcu/state, /oak/status, /vn200/status, /control/status` |  |  |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/safety/supervisor/mode` | asv_interfaces/SystemHealth | Mode + reasons; read by the actuator gate and mission |
| `/safety/collision_guard/state, /safety/geofence/state` | asv_interfaces (TBD) |  |

## Parameters and config
- Degraded-mode table: config, reviewed before each event.

## Exit criteria

- [ ] Each injected fault (sim/replay) produces its predefined mode
- [ ] Water: obstacle placed ahead -> boat stops short; geofence edge -> boat holds

## Notes
_None._

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-204..T-206)
