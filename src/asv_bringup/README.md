# asv_bringup

Launch files, layered config (`config/boat`, later `course`, `day`), udev rules, RViz configs.

| Status | Phase | Language |
| --- | --- | --- |
| implemented (sensor launches) | 1+ | Python launch + YAML |

`vn200.launch.py`, `oak.launch.py`, `um982.launch.py`, `mavros.launch.py` (Pixhawk link: MAVROS + pixhawk_monitor, `link:=eth|usb|serial`, `sim:=true`), `sensors.launch.py` (all integrated sensors, `sim:=true` for simulators, `rviz:=true`, `pixhawk:=true` adds the Pixhawk link). Per-hull numbers in `config/boat/` (`extrinsics.yaml`, `vn200.yaml`, `oak.yaml`, `um982.yaml`, `ardupilot_link.yaml` + `mavros.yaml` + `pixhawk.yaml` for the Pixhawk link). udev templates in `udev/` (installed by the `scripts/setup_*_host.sh` scripts). `config/cyclonedds.xml`: Cyclone DDS socket buffer for full-size raw images, installed to `/etc/asv/` by `scripts/setup_dds_host.sh` (D-021).

Full bring-up steps, topics, troubleshooting and design decisions: `docs/sensors/vn200.md`, `docs/sensors/oak_d_lr.md`, `docs/sensors/um982.md`, `docs/sensors/pixhawk.md`.
Plan and status: `PROJECT_MEMORY.md`.
