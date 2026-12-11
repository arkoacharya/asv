# asv_drivers

A folder (not a package) holding one package per device. Each driver package owns its
dependencies, a bench probe that runs without ROS, and a simulator speaking the device's
protocol, so it is tested before it meets the hardware (pattern set by `vn200_driver`).

| Package | Device | Status | Doc |
| --- | --- | --- | --- |
| `vn200_driver` | VectorNav VN-200 (attitude, rates, acceleration) | sim-verified (39 tests + sim integration); hardware pending | `docs/sensors/vn200.md` |
| `attitude_tf` | `base_footprint -> base_link` from the VN-200 | sim-verified (4 tests) | `docs/sensors/vn200.md` |
| `component_runner` | runs one component per process, respawn-safe (E-002) | sim-verified | `docs/sensors/oak_d_lr.md` |
| `oak_tools` | OAK-D LR monitor, horizon AE, probe, fake camera (Luxonis driver from apt) | sim-verified (39 tests + sim integration); hardware pending | `docs/sensors/oak_d_lr.md` |
| `um982_driver` | Unicore UM982 GNSS + dual-antenna heading | sim-verified, bench next (T-103) | `um982_driver/README.md`, `docs/sensors/um982.md` |
| `safety_mcu_bridge` | safety microcontroller (e-stops, battery, light) | skeleton (T-106) | `safety_mcu_bridge/README.md` |
| Livox Mid-360 | `livox_ros_driver2` (vendor) + our config | planned (T-104) | — |
| `pixhawk_tools` | Pixhawk V6X link: probe, monitor, simulator around `mavros` (apt) | sim-verified (simulator + ArduPilot SITL), bench next (T-105) | `docs/sensors/pixhawk.md` |
