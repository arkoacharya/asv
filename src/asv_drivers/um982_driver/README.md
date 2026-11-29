# um982_driver

Unicore UM982 dual-antenna GNSS driver: position, Doppler velocity, dual-antenna heading, receiver health, GNSS time for chrony.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (bench next) | 1 | T-103 | C++ (+ Python simulator and bag report) | own process (`um982_node`, respawn) |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

The UM982 gives the boat its **absolute position** (~1.5 m without corrections), **Doppler
velocity** (a few cm/s, never jumps) and **dual-antenna heading** (the only heading source;
the VN-200's yaw is never fused, D-004). Its PPS output disciplines the Jetson clock through
chrony, fed with coarse GNSS time by this driver, so every sensor shares GNSS time. A second
receiver port feeds the Pixhawk (Phase 2).

Full bring-up (steps with exit checks), wiring, antennas, troubleshooting and the argued design
decisions: **`docs/sensors/um982.md`**.

## Nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `um982_node` | component `asv::Um982Driver` (also an executable) | Serial link; find baud and our receiver port; check owned settings (write only on change, save only when verified); request binary logs on our port; decode; stamp at the GNSS epoch; heading rules; publish; chrony SHM feed |
| `um982_probe` | executable, no ROS | Bench check with the driver's code: `--scan`, `--query` (read only), stream + PASS/FAIL verdict, `--apply-settings [--save]`, `--send CMD`, `--factory-reset --yes` |
| `um982_sim.py` | tool | Fake UM982 on a pty: real protocol, its refusals (rate authorization, unknown commands, hidden CONFIG items), ports and bauds, a boat circling in waves, truth CSV |
| `um982_bag_report.py` | tool | Rates, gaps, solution types, static wander (sigma + correlation time), heading stats, timing, VN-200 vs UM982 yaw |

Core library `um982_core` (ROS-free, `include/um982_driver/`, `src/core/`): `protocol` (CRC32,
header, enums, ASCII replies, CONFIG/MODE/UNILOGLIST/VERSION parsing), `framer` (binary + text,
one-byte resync), `decoder` (BESTNAV, UNIHEADING, RECTIME), `epoch_clock` (host vs GNSS lower
envelope), `processor` (stamps, conventions, C-005 heading rules), `device` (session),
`chrony_shm`, `serial_port` (copy of vn200_driver's, with the E-012 fix).

## Interfaces

Subscribes: none.

Publishes (namespace `um982`):

| Topic | Type | Notes |
| --- | --- | --- |
| `/um982/fix` | sensor_msgs/NavSatFix | 10 Hz, frame `gnss_main`, GNSS epoch, ellipsoidal height, receiver sigmas |
| `/um982/velocity` | geometry_msgs/TwistWithCovarianceStamped | ENU Doppler velocity (label `enu`), epoch minus velocity latency |
| `/um982/heading` | asv_interfaces/GnssHeading | ANT1->ANT2: heading (compass) + yaw_enu, pitch, sigmas, baseline reported/measured, type, `valid` + reason |
| `/um982/status` | asv_interfaces/GnssStatus | link, solutions, sigmas, time (FINE, leap, host minus GNSS, stamping mode, chrony feed), CRC errors |
| `/um982/time_reference` | sensor_msgs/TimeReference | GNSS time of each whole second |
| `/diagnostics` | diagnostic_msgs/DiagnosticArray | `um982: link / position / heading / timing` |

## Parameters and config

Boat values: `src/asv_bringup/config/boat/um982.yaml`. The baseline length (`baseline_m`) is
computed by `um982.launch.py` from `gnss_main`/`gnss_aux` in `extrinsics.yaml` and passed only
when both are `measured: true` (or in simulation). Main parameters: `port`, `baud`,
`receiver_port` ("" = detect), `rates.{position,heading,time}_hz`, `settings.{apply,
persist_if_changed, rover_mode, pps, heading_length}`, `baseline_tolerance_m` (0.05),
`require_baseline` (true), `max_heading_stddev_deg` (1.0), `time_source` (auto/gnss/receive),
`chrony_shm_unit` (0; -1 off). Every parameter is declared read-only with a description.

## Exit criteria

- [x] Unit tests: framer resync on corrupted bytes, every decoder (incl. real captured frames), epoch stamping, heading validity rules, chrony SHM (42 tests)
- [x] `sim_integration.py` (probe against `um982_sim.py`) ends `RESULT: PASS`, also as a non-root user: clean link exact to float precision, flash written once, corrupted link, COM2 at another baud, refused rate, wrong baseline, undisciplined host clock, hidden setting, indoors
- [x] `um982.launch.py sim:=true`: all topics at rate, heading valid, diagnostics OK; `record_vn200.sh` records `/um982/*` next to the VN-200 topics
- [ ] Bench: `um982_probe` PASS; heading NARROW_INT with the measured baseline (docs steps 1-3)
- [ ] Static 30-min log: measured position wander (sigma and time constant) replaces the GUESS values in the DP study
- [ ] chrony selects the PPS source (`chronyc sources` shows `*`) and `/um982/status` host-clock check is OK
- [ ] Pixhawk sees the fix and GPS yaw on its own port (Phase 2)

## Links

- Integration doc: `docs/sensors/um982.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (T-103, D-004, C-005, D-018, D-019, C-015)
- Architecture: `docs/architecture/ARCHITECTURE.md`
