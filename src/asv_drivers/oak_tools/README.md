# oak_tools

OAK-D LR tooling around the Luxonis `depthai_ros_driver_v3`: monitor, horizon auto-exposure, bench probe, simulated camera.

| Status | Phase | Language |
| --- | --- | --- |
| sim-verified (hardware pending) | 1 | Python |

`camera_monitor` (`/oak/status`, diagnostics, restart watchdog), `horizon_ae` (exposure band on the water), `oak_probe` (bench test, no ROS), `fake_oak` (ray-cast simulator). The driver itself comes from apt (D-009).

`horizon_ae` sets the exposure window in an order that keeps every intermediate window inside
the sensor (`geometry.plan_region_update`, E-039); `fake_oak` counts any window that is not
(diagnostics key `Out-of-range AE windows`) and `test/sim_integration.py` requires none while
the bow pitches +-10 deg. `scripts/oak_doctor.sh` and `scripts/oak_crash_summary.py` collect
and read crash dumps and launch logs (E-018).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/oak_d_lr.md`.
Plan and status: `PROJECT_MEMORY.md`.
