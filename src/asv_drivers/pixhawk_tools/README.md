# pixhawk_tools

Pixhawk V6X link (T-105): bench probe, link monitor and simulator around MAVROS (apt).

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (simulator + ArduPilot Rover 4.7.2 SITL); bench next | 1 (link), 2 (gate uses it) | T-105 | Python | monitor: own process; MAVROS: own process (respawned) |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Make the MAVLink link between the Jetson and the Pixhawk provable on the bench and visible
in operation: the probe checks every link parameter, rate, loss, round trip and that
ArduPilot accepts the Jetson's RC overrides (on an unused channel, nothing moves); the
monitor publishes `/pixhawk/status` and keeps the message rates the Jetson needs; the
simulator speaks ArduPilot's MAVLink with its refusals so all of it is tested without
hardware. Bring-up, wiring, troubleshooting and the argued design: `docs/sensors/pixhawk.md`.

## Contents

| Name | Kind | Job |
| --- | --- | --- |
| `core/` | ROS-free, pymavlink-free | IDs (C-018), message plan + request policy, link baseline + 4.6/4.7 names + hazard checks, rate/loss/reboot meters, override-handshake logic, monitor decisions |
| `mavio.py` | pymavlink wrapper | one connection, meters on every packet, params with PARAM_ERROR handling, commands with retries |
| `pixhawk_probe` | CLI | bench test; `--apply-link-params [--reboot]` writes the baseline (disarmed only) |
| `pixhawk_monitor` | node, 1 Hz | `/pixhawk/status` (`AutopilotStatus`), `/diagnostics`; re-requests messages below 60 % of plan |
| `pixhawk_sim` | CLI | ArduPilot-like link: USB + network ports, hidden NET_ trees, reboots, overrides, faults |
| `test/sitl_compare.py` | manual | the probe scenarios against real SITL |

## Interfaces

Subscribes (monitor): `/mavros/state`, `/mavros/rc/in`, `/mavros/rc/out`, `/mavros/imu/data`,
`/mavros/global_position/raw/fix`, `/mavros/global_position/global`, `/mavros/sys_status`,
`/mavros/timesync_status`, `/mavros/battery`, `/diagnostics` (MAVROS router counters).
Calls: `/mavros/set_message_interval`. Publishes: `/pixhawk/status`, `/diagnostics`.

## Parameters and config

- `asv_bringup/config/boat/ardupilot_link.yaml`: addresses, ports, IDs, override timeout,
  hazard checks (probe, launch file and host script all read it).
- `asv_bringup/config/boat/pixhawk.yaml`: monitor (`low_fraction`, `stale_after_s`,
  `override_switch_channel`, warn levels).
- `asv_bringup/config/boat/mavros.yaml`: MAVROS IDs, plugin allowlist, timesync.

## Dependencies

MAVROS from apt (rosdep). **pymavlink** for the probe and simulator is not a rosdep
dependency (its key installs with pip, which Ubuntu 24.04 refuses, and it would break
`rosdep install` for the whole repo): `scripts/setup_pixhawk_host.sh --install` installs it
for the user; CI installs it in its own step. The monitor needs no pymavlink.

## Tests

`test_core.py` (22): names by firmware, baseline expansion, compare (hidden trees, reboot
pending, SITL), hazards, channel choice, packets, switch thresholds, refusal reasons, plan
load, request backoff, meters, monitor decisions (requests, reboot, warnings, no receiver).
`test_sim_probe.py` (11, needs pymavlink): factory board configured over USB with reboots,
linked board over the tools port, wrong GCS id, switch low, switch on the test channel, no
receiver, `RC_OVERRIDE_TIME 0`, firmware 4.6 names, firmware 4.4 (no networking), lossy link,
nothing answering.

## Exit criteria

- [x] Probe PASS against the simulator and ArduPilot Rover 4.7.2 SITL (sandbox, 2026-11-30)
- [x] MAVROS + monitor STREAMING against SITL; FCU reboot recovered (simulator)
- [ ] Bench: docs/sensors/pixhawk.md steps 1-7 on the real V6X
- [ ] Boat: link through a 10-minute run with 0 loss; RC takeover seen in `/pixhawk/status`

## Design decisions

In `docs/sensors/pixhawk.md` ("Design decisions"): Ethernet/UDP with a serial fallback;
MAVROS with an allowlist (no param/ftp/waypoint/setpoint plugins); the Jetson as the only GCS
id; message rates owned by the monitor; monitor off the control path; simulator vs SITL.

## Links

- Plan, decisions and status: `PROJECT_MEMORY.md` (T-105, D-020, C-018, E-020, E-021)
- Architecture: `docs/architecture/ARCHITECTURE.md` (Pixhawk row, actuation, safety layer 2)
