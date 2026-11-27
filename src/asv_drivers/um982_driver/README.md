# um982_driver

Unicore UM982 dual-antenna GNSS driver: position, Doppler velocity, dual-antenna heading, receiver health.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 1 | T-103 | C++ (+ Python simulator) | Drivers |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

The UM982 gives the boat its **absolute position** (~1 m without corrections), **Doppler
velocity** (a few cm/s, never jumps) and **dual-antenna heading** (the only heading source;
the VN-200's yaw is never used, D-004). Its PPS output disciplines the Jetson clock through
chrony, so every sensor shares GNSS time; PPS is wired to a Jetson GPIO and handled by the
kernel and chrony, not by this node. A second serial port feeds the Pixhawk's own estimator.

Built the same way as `vn200_driver`: a ROS-free core (CRC-checked framer that resyncs one
byte at a time, decoders, configuration check), a thin component, a bench probe with no ROS
and a simulator on a pty, so it is tested before it ever sees the receiver.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `um982_driver` | component `asv::Um982Driver` | Serial link; configure logs (read back and verify, write flash only on change); decode; stamp each fix at its GNSS epoch; publish |
| `um982_probe` | executable, no ROS | Bench check: identity, firmware, log rates, position and heading solution types, baseline length vs. the tape-measured one, PASS/FAIL |
| `um982_sim.py` | tool | Fake UM982 on a pty, same protocol, driven by a trajectory; used by tests and `sim:=true` |

## Interfaces (planned)

Subscribes:

_None yet._

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/um982/fix` | sensor_msgs/NavSatFix | 10-20 Hz, main antenna, stamped at the fix epoch, covariance from the receiver sigmas, duplicate epochs dropped |
| `/um982/velocity` | geometry_msgs/TwistWithCovarianceStamped | ENU Doppler velocity |
| `/um982/heading` | asv_interfaces/GnssHeading (new) | Heading (true, clockwise), pitch, baseline length, sigma, solution type, `valid` |
| `/um982/status` | asv_interfaces/GnssStatus (new) | Link, solution types, satellites, sigmas, differential age, host-clock check |
| `/um982/time_reference` | sensor_msgs/TimeReference | GNSS time, for checking the host clock |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | `um982: link / position / heading / timing` |

## Parameters and config

- `port` (`/dev/asv/um982`, udev name), `baud`, output rates.
- `baseline_m` and `baseline_tolerance_m`: from `extrinsics.yaml` (antenna positions); heading
  is `valid` only when the receiver's own baseline length agrees.
- Rules from C-005: heading is `valid` **only at NARROW_INT**; baseline LENGTH is taken from
  UNIHEADINGA; position sigmas come from the receiver, never a constant.

## Exit criteria

- [ ] Unit tests: framer resync on corrupted bytes, every decoder, epoch stamping, heading validity rules
- [ ] `sim_integration.py` (driver against `um982_sim.py`) ends `RESULT: PASS`
- [ ] Bench: `um982_probe` PASS; heading NARROW_INT with the measured baseline
- [ ] Static 30-min log: measured position wander (sigma and time constant) replaces the GUESS values in the DP study
- [ ] chrony selects the PPS source (`chronyc sources` shows `*`) and `/um982/status` host-clock check is OK
- [ ] Pixhawk sees the fix on its own port (checked in Phase 2)

## Notes
- Interfaces to add to `asv_interfaces` when implementing: `GnssHeading`, `GnssStatus`.
- Host setup script to add: `scripts/setup_um982_host.sh` (udev, dialout) and
  `scripts/setup_chrony_pps.sh` (pps-gpio overlay, chrony refclock).

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-103)
