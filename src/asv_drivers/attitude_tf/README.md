# attitude_tf

`base_footprint -> base_link` roll/pitch at 200 Hz from the VN-200, through its mounting.

| Status | Phase | Language |
| --- | --- | --- |
| sim-verified (hardware pending) | 1 | C++ |

Component `asv::AttitudeTf`; also publishes `/attitude_tf/roll_pitch` for plotting.

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/vn200.md`.
Plan and status: `PROJECT_MEMORY.md`.
