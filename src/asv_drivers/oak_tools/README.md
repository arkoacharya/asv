# oak_tools

OAK-D LR tooling around the Luxonis `depthai_ros_driver_v3`: monitor, horizon auto-exposure, bench probe, simulated camera.

| Status | Phase | Language |
| --- | --- | --- |
| sim-verified (hardware pending) | 1 | Python |

`camera_monitor` (`/oak/status`, diagnostics, restart watchdog), `horizon_ae` (exposure band on the water), `oak_probe` (bench test, no ROS), `fake_oak` (ray-cast simulator). The driver itself comes from apt (D-009).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/oak_d_lr.md`.
Plan and status: `PROJECT_MEMORY.md`.
