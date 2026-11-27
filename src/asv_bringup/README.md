# asv_bringup

Launch files, layered config (`config/boat`, later `course`, `day`), udev rules, RViz configs.

| Status | Phase | Language |
| --- | --- | --- |
| implemented (sensor launches) | 1+ | Python launch + YAML |

`vn200.launch.py`, `oak.launch.py`, `sensors.launch.py` (all integrated sensors, `sim:=true` for simulators, `rviz:=true`). Per-hull numbers in `config/boat/` (`extrinsics.yaml`, `vn200.yaml`, `oak.yaml`).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/vn200.md, docs/sensors/oak_d_lr.md`.
Plan and status: `PROJECT_MEMORY.md`.
