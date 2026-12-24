# pixhawk_tools

Pixhawk V6X link (T-105): bench probe, link monitor and simulator around MAVROS (apt); the
MAVLink link of the console's Vehicle view (T-414).

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| USB probe bench-verified (2026-12-10); MAVROS over USB via relay sim-verified; vehicle link (`autopilot.py`) sim-verified + checked on ArduPilot Rover 4.7.3 SITL (2026-12-25) | 1 (link), 2 (gate uses it) | T-105, T-414 | Python | monitor, relay, MAVROS: one process each (relay and MAVROS respawned); the vehicle link runs inside the console |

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
| `pixhawk_probe` | CLI | bench test; `--apply-link-params [--reboot]` writes the baseline (disarmed only); on USB goes through MAVROS's tools endpoint (127.0.0.1:14561) when MAVROS holds the port |
| `core/framing.py` | ROS-free | cuts a byte stream into whole MAVLink v1/v2 frames (resyncs on junk) |
| `devices.py` | ROS-free | who holds a tty (`/proc/*/fd`): one tty, one reader |
| `pixhawk_relay` | CLI, no ROS | USB/UART link (C-020): exclusive open, frames to MAVROS over UDP 127.0.0.1:14555 <-> 14556, reopens 0.2 s after the device returns (E-030) |
| `pixhawk_monitor` | node, 1 Hz | `/pixhawk/status` (`AutopilotStatus`), `/diagnostics`; re-requests messages below 60 % of plan |
| `pixhawk_sim` | CLI | ArduPilot-like link: USB (`--pty`, with `--unplug-at`) + network ports, hidden NET_ trees, reboots, overrides, faults; outputs as Rover OmniX computes them in MANUAL (`asv_common.vehicle.predict_outputs`, SITL-checked); motor test (`MAV_CMD_DO_MOTOR_TEST`: arms, own timeout, timeout 0 stops, a disarm does not, an overlapping test leaves the first motor running); `--vehicle FILE` applies a vehicle mapping, `--rc-file FILE` moves the receiver's sticks, `--safety on` refuses motor tests |
| `autopilot.py` | ROS-free link | the console Vehicle view's link (T-414): a thread owns one MavIO (MAVROS tools endpoint, else the free USB port), keeps HEARTBEAT / RC_CHANNELS / SERVO_OUTPUT_RAW / STATUSTEXT, runs one job at a time (read and write parameters with read-back, reboot and reconnect, motor test, stop first in the queue) |
| `test/sitl_compare.py` | manual | the probe scenarios against real SITL |
| `test/sitl_vehicle.py` | manual | the vehicle link and mapping model against ArduPilot Rover SITL: apply + reboot + read back, each corner's spin, reversal, stop, overlap, disarm, sticks vs `predict_outputs` (20 checks) |

## Interfaces

Subscribes (monitor): `/mavros/state`, `/mavros/rc/in`, `/mavros/rc/out`, `/mavros/imu/data`,
`/mavros/global_position/raw/fix`, `/mavros/global_position/global`, `/mavros/sys_status`,
`/mavros/timesync_status`, `/mavros/battery`, `/diagnostics` (MAVROS router counters).
Calls: `/mavros/set_message_interval`. Publishes: `/pixhawk/status`, `/diagnostics`.

## Parameters and config

- `asv_bringup/config/boat/ardupilot_link.yaml`: link type (`link.type: usb|eth|serial`),
  devices, relay ports, tools port, addresses, IDs, override timeout, hazard checks (probe,
  launch file and host script all read it).
- `asv_bringup/config/boat/pixhawk.yaml`: monitor (`low_fraction`, `stale_after_s`, warn
  levels). The takeover switch's channel comes from the vehicle mapping (`asv_common.vehicle`,
  `~/asv_data/vehicle/active.yaml`, set only in the console's Vehicle view, T-414); the
  monitor re-reads it when it changes. The probe reports whether the Pixhawk matches it
  (*vehicle mapping* check, read only).
- `asv_bringup/config/boat/mavros.yaml`: MAVROS IDs, plugin allowlist, timesync.

## Dependencies

MAVROS from apt (rosdep). **pymavlink** for the probe and simulator is not a rosdep
dependency (its key installs with pip, which Ubuntu 24.04 refuses, and it would break
`rosdep install` for the whole repo): `scripts/setup_pixhawk_host.sh --install` installs it
for the user; CI installs it in its own step. The monitor and the relay need no pymavlink. pyserial (`python3-serial`, rosdep) for any
serial/USB URL in pymavlink.

## Tests

`test_core.py` (22): names by firmware, baseline expansion, compare (hidden trees, reboot
pending, SITL), hazards, channel choice, packets, switch thresholds, refusal reasons, plan
load, request backoff, meters, monitor decisions (requests, reboot, warnings, no receiver).
`test_relay.py` (5): frame lengths, resync on junk, passes both ways, drops strangers, reopens
within ~0.5 s of a replug. `test_devices.py` (3): holder detection, MAVROS/relay recognised.
`test_autopilot.py` (5, needs pymavlink): the Vehicle view's link against the simulator: URL
choice; read the mapping, plan, write with read-back, reboot and reconnect, read back equal;
a motor test moves exactly its output (rear left = Motor3 = output 5 at 1540 us), arms, ends by
the autopilot's own timeout; a long one stopped early; a reversed output spins the other way;
refusals carry ArduPilot's reason; live sticks from `--rc-file`.
`test_sim_probe.py` (14, needs pymavlink): USB over a pty (direct), refuses a held tty,
unplug/replug; factory board configured over USB with reboots,
linked board over the tools port, wrong GCS id, switch low, switch on the test channel, no
receiver, `RC_OVERRIDE_TIME 0`, firmware 4.6 names, firmware 4.4 (no networking), lossy link,
nothing answering.

## Exit criteria

- [x] Probe PASS against the simulator and ArduPilot Rover 4.7.2 SITL (sandbox, 2026-11-30)
- [x] MAVROS + monitor STREAMING against SITL; FCU reboot recovered (simulator)
- [x] Bench: probe over USB on our V6X, link params applied, override handshake PASS (2026-12-10)
- [x] MAVROS over USB via the relay: 12 s unplug recovered at replug (simulator pty, 2026-12-21)
- [x] Bench U0-U1 over USB on the Jetson: check PASS, probe 0 loss, RTT p95 4.9 ms (2026-12-24)
- [x] Bench U2: MAVROS over USB STREAMING, 0 dropped, RTT 1.9 ms (2026-12-24)
- [x] Bench U3-U4 (probe beside MAVROS; unplug = power cycle recovered, no restart) (2026-12-24)
- [ ] Bench U6 (10 min, 0 loss); U5 again once the Pixhawk has its own 5 V
- [ ] Boat: link through a 10-minute run with 0 loss; RC takeover seen in `/pixhawk/status`

## Design decisions

In `docs/sensors/pixhawk.md` ("Design decisions"): USB through a relay for now (C-020, vs MAVROS on the tty, mavlink-router, a restart watchdog); Ethernet/UDP as the target (D-020);
MAVROS with an allowlist (no param/ftp/waypoint/setpoint plugins); the Jetson as the only GCS
id; message rates owned by the monitor; monitor off the control path; simulator vs SITL.

## Links

- Plan, decisions and status: `PROJECT_MEMORY.md` (T-105, D-020, C-018, C-020, E-020, E-021, E-030)
- Architecture: `docs/architecture/ARCHITECTURE.md` (Pixhawk row, actuation, safety layer 2)
