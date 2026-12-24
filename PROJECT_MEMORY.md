# PROJECT_MEMORY: RoboBoat 2027 ASV

Last updated: 2026-12-25 02:30 (Claude, feature-integration chat: `main` (T-203 actuator gate and control switch) merged into `feat/F-01-hold-heading-lock` with the Vehicle view (T-414): the gate now reads the vehicle mapping (channels, stick reversal, calibration) and `PILOT_STEER_TYPE` is written only by the mapping; this chat's E-035 was the planning chat's E-036; console rail cut off on a laptop (E-040); branch not merged into `main`); earlier, 2026-12-25 early morning (same chat: console Vehicle view, the motor and controller configuration panel, sim-verified and SITL-checked (T-414, D-028, C-023, Q-029)); 2026-12-25 (Claude, planning chat: actuator gate and control switch work on the real Pixhawk (Apon's bench run); `feat/T-203-actuator-gate` and with it `feat/F-01-hold-heading-lock` merged into `main` (T-203, T-413, T-412, F-01, F-41)); the same night (Claude, feature-integration chat: console Hold view (hold, release, auto-hold switch, simulator push pad) sim-verified through the ROS sim stack, launch-argument leak fixed, same branch `feat/F-01-hold-heading-lock`, not merged (T-413, C-022, E-034; Q-028 answered)); earlier that evening: auto-hold + hold margin sim-verified, controller speed bug fixed, same branch `feat/F-01-hold-heading-lock`, not merged (T-412, D-026, E-033, Q-028)); earlier: position hold + heading lock sim-verified (F-01, F-41, T-403..T-407, D-023..D-025, C-021); earlier the same day: Pixhawk chat, MAVLink over USB bench-verified U0-U4 (T-105, C-020, E-030)

The single source of truth for **what we are building, what was decided and why, what is
done, what broke, and what is next**. Every chat and agent reads it before working and updates
it before finishing. The git documentation is written from it.

---

## 1. How to use this file

**Read first.** Before any work: section 5 (status), the phase you are working on in section 6,
the decisions and plan changes it cites (sections 7-8), then the package README.

**Update last.** Before ending a work session, in this order:

1. `Last updated:` line (date + who).
2. Section 5 (status) and the task rows you touched in section 6 (`todo / doing / done / blocked / dropped`).
3. A new entry at the **top** of section 9 (execution log): what was done, how it was verified, what is left.
4. Section 10 for anything that broke (even if fixed), section 12 for new questions, section 13
   for checks that need hardware.
5. Section 7 for a new standing decision, section 8 when the plan changes; mark the old entry
   `Superseded by C-0xx` instead of deleting it.
6. Section 15 if a package changed status.
7. Run `python3 tools/check_repo.py` (IDs defined and unique, sections present).
8. Mirror this file to the claude.ai Project doc `claude/project-memory.md`, so chats in the
   RoboBoat Project see it. The repo file wins; if they differ, sync from the newer one.

**ID scheme.** IDs are never reused or renumbered.

| Prefix | Meaning | Defined as |
| --- | --- | --- |
| `D-nnn` | Standing decision, with alternatives and reason | `### D-001 · title` in section 7 |
| `C-nnn` | Change to the plan (vs. the architecture doc or an earlier decision) | `### C-001 · title` in section 8 |
| `E-nnn` | Error / failure: symptom, cause, fix, lesson | `### E-001 · title` in section 10 |
| `Q-nnn` | Open question | table row in section 12 |
| `T-pnn` | Task; `p` = phase | table row in section 6 |

**Style.** Short entries, facts with numbers, links for detail. Write what was *observed*
separately from what is *assumed*. When a section passes 50 entries, move the oldest to
`docs/memory/archive/YYYY-MM.md` (see the README there).

---

## 2. Mission and scope

- **Goal:** a fully autonomous surface vehicle for **RoboBoat 2027** (RoboNation). Apon is the
  team's only AI/software engineer; the whole software stack is written with Claude.
- **In scope:** Task 1 Evacuation Route (entry and exit gates), Task 2 Debris Clearance
  (channel, debris field, beacon rescue orbits), Task 3 Emergency Response Sprint (speed run),
  Task 5 Navigate the Marina (docking). Names from the 2026 handbook; recheck against 2027 (Q-002).
- **Out of scope for now:** the sound-signal task (Harbor Alert), delivery actuators. They slot
  in later as new skills without touching lower layers.
- **Environment:** heavy waves on the competition river (Apon). Holding position and heading,
  and returning to the path after a push, are first-class requirements.
- **Principles:** robust before clever; every layer testable alone (unit, replay, simulation);
  nothing depends on pre-surveyed coordinates (course assigned late, 2026 handbook section 3.5);
  every decision argued against alternatives before it is taken.

- **2027 changes the task set** (handbook analysis, 2026-12-19; Project doc
  `claude/handbook-analysis.md`, map in `docs/strategy/README.md`): RoboBoat 2027 is 18-23 Feb
  2027; submission deadline 13 Jan 2027; a Proof of Readiness video (autonomous pass through two
  gate pairs) gates deployment; tasks T1 Safe Passage, T2 Sprint, T3 Marina, T4 Delivery Run,
  T5 Dynamic Response (RoboCommand). The scope above uses 2026 names; the proposed 2027 focus
  (`claude/finals-strategy.md`) waits for Apon (Q-023) and TeamTime #2 (14 Jan 2027).

---

## 3. Hardware baseline

| Function | Device | Link to Jetson | Job | Status |
| --- | --- | --- | --- | --- |
| Compute | Jetson Orin Nano 8 GB, Ubuntu 24.04 / JetPack 7.2 | — | Everything autonomous | in hand |
| Autopilot | CUAV Pixhawk V6X **v1 (board id 53, MEASURED)**, ArduPilot Rover **4.7.3** | **USB now** (MAVROS via `pixhawk_relay`, C-020); Ethernet UDP MAVLink2 (D-020) once the cable works (Q-026); TELEM2 serial fallback | Thruster mixing, RC takeover, failsafes | bench 2026-12-10: probe step 2 PASS over USB (NET_/MAV_ params, override handshake); Ethernet `Link detected: no` with the home-made cable (Q-026); RC chancount 0 (Q-014); USB power only, no power module |
| Propulsion | 4 x Blue Robotics T200, OmniX (FRAME_CLASS=2, FRAME_TYPE=2) | via Pixhawk | Holonomic: surge, sway, yaw | decided (D-003) |
| IMU / attitude | VectorNav VN-200, own GNSS antenna | USB-serial, 921600 | Roll, pitch, rates, acceleration; yaw + magnetometer logged, not fused (D-004) | code done incl. magnetometer, sim PASS; bring-up on the Jetson in progress (T-101) |
| GNSS + heading | Unicore UM982 on a GNSS.STORE ELT0213r1 board, two antennas (being bought), PPS | USB-C (bridge to COM1, to confirm); J1 JST: COM2 to Pixhawk, PPS to a Jetson GPIO | Position, Doppler velocity, dual-antenna heading, time | code done, sim PASS; bench next (T-103) |
| Camera | Luxonis OAK-D LR (USB or PoE: Q-008) | USB 3 | Colour 1920x1200@30 (H.265), stereo 1280x800@15 | code done, sim PASS; not yet run on hardware |
| LiDAR | Livox Mid-360, mounted upside down | Ethernet | Obstacles, buoy and dock geometry | planned (T-104) |
| RC | Transmitter + ExpressLRS receiver (confirm: Q-014) | to Pixhawk | Manual control, takeover switch | to verify |
| Safety | Hardware e-stops (physical + wireless), electrical safety items | — | Cut thruster power | in hand; MCU bridge planned (T-106) |

| Bench extras | Slamtec RPLIDAR A2M12 (2D, 360 deg) and Luxonis OAK-D W | USB | Proposed near-range ring and wide near stereo for docking and crossings (`mission-mastery-brainstorm.md` 3; X-01..X-03) | in hand, not integrated (`lidar_ring`, `near_stereo` in the registry, planned) |
Replaced earlier: RPLIDAR A2M12 (2D) -> Mid-360; generic GPS module -> UM982. Upgrades from
the Components chat not yet adopted: Q-009.

---

## 4. Architecture summary

Full design: `docs/architecture/ARCHITECTURE.md` (snapshot of 2026-10-13, with a table of what
later changes superseded). Rules: `docs/conventions.md`.

```text
sensors -> drivers -> localization (gnss_frontend, 2 EKFs, monitor) --------------------+
                   -> perception (detector, classifier, ranging, LiDAR) -> world model  |
                                        (tracker, semantic map) -> planning             |
mission (BT) -> skills (actions) -> guidance (references, odom frame) -> control (DP) <-+
                                                 -> actuator gate -> MAVROS -> Pixhawk -> thrusters
safety (guard, geofence, supervisor) watches everything and can stop the gate.
system (feature manager, D-022): every capability is a feature; on_demand features run only
while a task holds a lease; health on /system/health, decisions on /system/events.
```

- **Estimation:** heading from UM982 only; attitude from VN-200; two `robot_localization` EKFs
  (odom without GNSS position, map with it); frames `map -> odom -> base_footprint -> base_link`.
- **Perception and world:** one YOLO TensorRT engine with horizon-band tiling; LiDAR clustering;
  fusion in an IMM-EKF tracker; semantic layer for gates, channel, marina.
- **Control:** dynamic positioning in the odom frame: wave filter + accelerometer disturbance
  observer + cascade controller + heading-priority allocation (C-008); the same controller
  follows paths through a moving reference.
- **Mission:** BehaviorTree.CPP v4; skills are action servers; time-budget manager.
- **Safety:** hardware e-stop -> ArduPilot override timeout -> actuator gate -> collision guard
  -> geofence -> supervisor with degraded modes decided in advance.
- **Features (D-022):** `asv_bringup/config/features.yaml` lists all ~40 capabilities with their
  needs and status; `asv_system` activates them on demand (leases, dependency order, health gate,
  GPU/CPU budgets, proven-only in profile boat). Design: `docs/architecture/FEATURES.md`.

---

## 5. Current status

- **Vehicle view: the motor and controller configuration panel (T-414, 2026-12-25, branch
  `feat/F-01-hold-heading-lock`, which also has `main` since 02:20; not merged into `main`).** Apon: "a motor configuration panel, where I can modify it anytime ... the
  numbering and channel mixing have been mixed up before and the boat navigated wrongly, so this
  panel must be the only place this mapping is set." Console view 11 *Vehicle* (key `-`): the
  OmniX top view; per thruster its output pin, direction, label and spin-check (the motor number
  is the corner, D-028); **spin test** = ArduPilot's Motor Test (C-023): say which thruster moved
  and which way, four answers give the corrected wiring; transmitter: turn, forward, sideways,
  mode, takeover, arm with live values, stick reversal, **Detect**; Read, **Apply** (write,
  reboot, read back), save, load, reset, history. Active mapping `~/asv_data/vehicle/active.yaml`,
  written only by Apply; design default `asv_bringup/config/boat/vehicle.yaml`; model
  `asv_common.vehicle` (the OmniX table moved there from omnix.py). Redirected to it:
  pixhawk_monitor's takeover channel (its parameter removed), pixhawk_probe (read-only drift
  check), pixhawk_sim (`--vehicle`, mavros.launch.py sim). Verified: colcon suites green
  (asv_common vehicle 74, pixhawk_tools 50, asv_console 84, control/sim/guidance); the ROS console
  node driving pixhawk_sim over MAVLink (read, apply with reboot, spins confirmed); Chrome clicks
  on the laptop simulator (its hull is miswired on purpose: found and fixed in 8 spins; phone and
  night layouts); ArduPilot Rover 4.7.3 SITL 20/20 (`pixhawk_tools/test/sitl_vehicle.py`). Found
  on SITL: the default `PILOT_STEER_TYPE 0` reverses the turn whenever the throttle is negative,
  Jetson overrides included (the planning chat's **E-036**; the mapping sets 3), a disarm does not stop a motor test,
  an overlapping motor test runs both motors, OmniX in MANUAL scales throttle and steering
  together (pitfalls 37-41). **Not yet run on the boat**: section 13. **Merged with T-203 (02:20):**
  the gate reads channels, stick reversal and calibration from the applied mapping (re-read while
  idle; the design default carries the MEASURED calibration of 12 December); `PILOT_STEER_TYPE` is
  written only by the mapping (the link baseline and `control_switch` check it); the panel refuses
  spins and Apply while the gate is engaging or engaged. E-040: the view rail was cut off on a
  laptop window (fixed: compacts and scrolls).
- **Actuator gate (T-203, 2026-12-24/25, planning chat), in `main` since 2026-12-25.**
  `/control/actuator_gate` is the only writer of `/mavros/rc/override`; `control_switch.lua` on the Pixhawk
  decides who may drive. Channel 6 low = only the sticks, high = only the Jetson; low -> high engages; a
  takeover, disarm, lost link or mode change latches; a task never resumes. Firmware in the loop
  (`asv_bringup/test/sitl_gate.py`: Rover 4.7.3 + script + MAVROS + feature manager + gate) all PASS.
  **On the real Jetson and Pixhawk (Apon, 2026-12-25):** engages; `gate nudge --surge 0.15` moved outputs 3-6
  by +56 us each, as in the simulation; channel 6 low in the middle of a nudge: "the gate let go: the Pixhawk
  gave the boat to the pilot". **Not known yet:** whether each output drives the corner and direction in
  `vehicle.yaml` (Apon is building the motor configuration panel, PLAN.md feature 3; T-208), and the FlySky
  failsafe presets (T-207). Registry status stays sim-verified until those two are done.
- **Console Hold view (T-413, 2026-12-24 night, merged 2026-12-25).** Apon: keep the hold
  features "as a button on the console ... I'll lock position from console and then push the boat
  by my hand". View 6 *Hold*: Hold here (position, heading or both; margin; heading lock; waves;
  time limit), Release, re-anchor, auto-hold on/off, a top-down plot of the hold point, margin
  and trail, the controller's estimated push and inputs, hold events, and *Can a hold move the
  boat?*; on the simulator a push pad. The console leases station_keep as holder `console` and
  sends one hold goal: no thrust from the page (C-022). Verified: console 75 tests (14 new),
  `sim_e2e.py` 38 checks (new section 8 drives the console's HTTP API against the ROS sim stack),
  Chrome clicks against both simulators. Found E-034: the console could not start inside
  `sim.launch.py` or `boat.launch.py`. **Boat, from the "ASV ROS 2 feature plan" chat (not in the
  repo):** Rover 4.7.3 flashed; probe: link params PASS, override handshake in 39 ms, 0 of 1069
  lost, RTT 19.5 ms. Later that evening (same chat): the receiver works (manual arming, driving and
  switching sides on channel 6); the first script let the sticks drive with channel 6 HIGH while
  the Jetson was silent, so the strict `control_switch.lua` replaced it (LOW: only the sticks; HIGH:
  only the Jetson; Jetson silent: HOLD, motors stopped), installed on the real Pixhawk in practice
  mode with `~/practice_mode.py on` (`SCR_ENABLE 1`, `SCR_USER1` 1 practice / 0 competition),
  SITL-tested. Now in the repo as `control_switch.lua` with its installer (T-203, above). The gate must send steering, throttle and sideways together, each within
  0.4 s, or the script stops the motors. `RC3_TRIM` must be 1500. On the boat the Hold buttons reach no thruster until the motor
  map is checked, odometry (feature 1) exists and the controller leaves shadow mode; the first test is the shadow hand-push with
  `profile:=bench` (section 13, console README).
- **Auto-hold and hold margin (T-412, 2026-12-24 evening, merged 2026-12-25).** The boat now
  holds station by itself whenever it should be still and no task moves it (`/guidance/auto_hold`,
  boot feature; yields to any task with a motion feature, resumes after; `task auto-hold on|off`).
  Every position hold has a margin (1 m default) with events for leaving, coming back, being
  overpowered and re-anchoring beyond 10 m (D-026). Found and fixed a controller bug: transits
  ran 20-30 % fast (E-033). Sim: guidance 41 tests, sim 18, control 15; `sim_e2e.py` 24 checks
  pass. On the boat auto-hold is off until the actuator gate (T-203) says "engaged".
- **Position hold and heading lock (F-01, F-41, 2026-12-24, feature-integration chat),
  merged into `main` 2026-12-25.** `asv_control` (DP controller, Python,
  D-023), `asv_guidance` (reference generator, hold and path actions, heading lock, `task` CLI) and
  `asv_sim` (3-DOF OmniX hull in waves, closed loop, `/sim/boat`). Position and heading holds are
  independent per goal (PLAN.md feature 4); one OmniX table `asv_control/core/omnix.py` (C-021).
  Registry `hold_fast` and `guidance` **sim-verified**: 50 unit / closed-loop tests
  (control 15, guidance 23, sim 12; asv_system 26 still green) and `asv_bringup/test/sim_e2e.py`
  through the feature manager (new CI step), 3 runs in a row: hold 0.16-0.18 m RMS with the lock
  at 13-14 s, each hold alone, 20 m square 0.08-0.10 m cross-track with 4 locks, push recovered, features
  idle before and released after. Not covered: real localization (feature 1), firmware in the loop
  (feature 2), gains (hull numbers GUESS, T-401). On the boat it runs in shadow until T-203.
- **2026-12-21 (feature-integration chat):** repo brought in sync with every chat (T-007): the
  console chat's unpushed 2026-12-11 work recovered from its transcript (E-029) and the viewer
  branch merged, IDs renumbered. New package **`asv_system`** (D-022): feature registry
  (`asv_bringup/config/features.yaml`, 43 features, 8 skills), feature manager with leases,
  `FeatureNode` base, health and event reporting, CLI; v1 contracts in `asv_interfaces` (T-008);
  `boat.launch.py`, `sim.launch.py`, `system.launch.py`; CI lint (T-012); documentation index,
  strategy map, Hold-Fast study in the repo. Sandbox: all 26 packages build, `colcon test` 0
  failures; asv_system 26 tests (5 runs in a row), console 61. Next: Jetson bring-up of the
  manager (section 13), then features one by one on `FeatureNode` (Apon chooses).
- **Where things really are (2026-11-28):** the **Jetson** runs JetPack 7.2.1 (L4T R39.2.1,
  Ubuntu 24.04) with ROS 2 Jazzy, the repo cloned and built (22 packages). The **OAK-D LR** is
  on the bench: probe passes (C-012); the ROS driver runs (E-009, E-010 fixed) and the browser
  viewer shows colour + depth; depth accuracy, unplug test and bench bag still to do. Apon chose the OAK-D LR before the VN-200.
  Laptop not set up yet.
- **Verified in a cloud sandbox today** (RoboStack Jazzy): all 22 packages build; `colcon test`
  121 tests, 0 failures, 1 skipped (needs the `depthai` Python module); VN-200
  `sim_integration.py` PASS (clean and corrupted link); OAK `sim_integration.py` PASS
  (rates, depth on water, horizon AE, watchdog restart).
- **VN-200 (T-101, 2026-11-28):** driver now also publishes the magnetometer
  (`/vn200/mag`, `/vn200/mag_uncompensated`, 50 Hz), pressure and temperature; yaw stays in
  `/vn200/imu`; `scripts/record_vn200.sh` logs every VN-200 topic. Sandbox: 136 tests pass,
  VN-200 `sim_integration.py` PASS (clean, magnetometer, corrupted). On the Jetson: steps 0-2
  bench bring-up done 2026-11-29 (steps 0, 1, 2, 4 on the real unit; see execution log
  for what is deferred: roll sign, outdoor INS/GNSS, bench bag, magnetometer calibration).
- **UM982 (T-103, 2026-11-29, own chat):** `um982_driver` written to the driver pattern
  (binary BESTNAV/UNIHEADING/RECTIME, CRC32 framer, epoch stamps with host-clock fallback,
  C-005 heading rules, owned settings written only on change, chrony SHM time feed), probe,
  simulator (models refusals), bag report; `GnssHeading`/`GnssStatus`; `gnss_main`/`gnss_aux`
  in URDF and extrinsics (placeholders); `um982.launch.py`; host + chrony scripts. Sandbox:
  um982_driver 42 tests, repo 182 tests 0 failures; `sim_integration.py` 9/9 PASS as non-root;
  `record_vn200.sh` records `/um982/*` with the VN-200 topics. Waiting on the Jetson: command
  output (firmware, USB bridge, COM port, GPIO table), antennas (being bought), PPS wiring.
- **Next up (Apon, 2026-11-29):** T-103 UM982 driver + PPS/chrony in its **own chat** (it
  leads T-103); the T-101 chat resumes later with the VN-200 outdoor checks (fix, INS
  TRACKING, bench bag, roll sign, magnetometer calibration once mounted). Then T-102 loose
  ends -> T-104 Livox -> T-105 MAVROS. Laptop setup (T-003) when convenient.
- **Pixhawk link (T-105, 2026-11-30, own chat):** new package `pixhawk_tools` (probe,
  monitor, simulator; D-020, C-018): Ethernet UDP (Pixhawk NET_P1 client -> Jetson
  192.168.144.10:14550 for MAVROS, NET_P2 server :14560 for tools), Jetson = system 245 =
  the only accepted GCS, MAVROS with a plugin allowlist (no param/ftp/waypoint/setpoint),
  message rates owned by `pixhawk_monitor` (`/pixhawk/status`). `ardupilot_link.yaml` is
  the one source of addresses/IDs; `pixhawk_probe --transport usb --apply-link-params
  --reboot` configures a factory Pixhawk. Verified in the sandbox against **ArduPilot Rover
  4.7.2 SITL** (built from source) and the simulator: probe, refusal diagnoses, MAVROS +
  monitor STREAMING, FCU reboot recovered. Repo: 263 tests, 0 failures. Next: Apon's bench
  steps 0-7 (`docs/sensors/pixhawk.md`); needs Q-022 answered.
- **Pixhawk over USB (T-105, 2026-12-21, Pixhawk chat):** Ethernet gave no link on the bench
  (Q-026); Apon chose USB as the link. `link.type: usb` in `ardupilot_link.yaml` is now the
  default of the launch, the probe and the host check. New `pixhawk_relay` owns the tty
  (exclusive) and relays MAVLink frames to MAVROS over localhost UDP; it reopens the port
  0.2 s after it returns, where MAVROS alone waits up to 30 s (E-030). MAVROS also opens a
  tools endpoint (127.0.0.1:14561) so `pixhawk_probe` works beside it; the probe refuses a tty
  held by anything else. Simulator: `--pty` USB stand-in with `--unplug-at`. Verified in the
  sandbox: 12 s unplug -> MAVROS reconnected at the replug, STREAMING 5 s later; probe through
  the endpoint PASS; pixhawk_tools 44 tests. **Bench 2026-12-24 (Jetson): U0-U4 PASS** —
  MAVROS over USB STREAMING, 0 dropped, RTT 1.9 ms, all streams at plan; probe beside MAVROS
  PASS; cable pull (= power cycle, USB-powered) recovered without restart. Next: U6 (10 min),
  RC receiver (Q-014), own 5 V for the Pixhawk, then T-201/T-203.
- **Viewer recording + raw-frame transport (T-110, 2026-12-11):** the 8080 viewer records the
  colour feed to MP4 for a set time (every received frame, full size, exact colour, a timestamp
  CSV for labelling) or a ROS bag. Found: full-size raw frames (`rgb:=raw`) are mostly lost by
  ROS transport with default settings (E-025); `sudo ./scripts/setup_dds_host.sh` fixes it
  (D-021; sandbox 30.1 of 30 frames/s). Branch `feat/T-110-viewer-recording`, not merged.
- **Operator console (T-112, 2026-11-30, own chat):** new package `asv_console` (C-017): one
  page in any browser on the boat's network (port 8090) with camera + detections + heading
  tape, chart, navigation plots (incl. the T-111 heading comparison), missions with preflight,
  every parameter of every node plus curated panels and profiles, processes, recording, logs;
  control lease, competition-mode run lock (handbook 5.3), audit log. Mission files in
  `asv_bringup/config/missions/` (Runs A/B/C, semis, tests), simulated course
  `config/course/sim_lake.yaml`, `RunMission` + `MissionStatus` in `asv_interfaces` (the
  contract T-701 implements). Sandbox: 40 tests (colcon, 0 failures); ROS node against
  `sensors.launch.py sim:=true`: GNSS/heading/IMU/camera tiles live, parameters, images,
  depth, MCAP recording. Jetson bring-up: README steps 2-7 (section 13).
- **Two chats share this repo and this file:** `git pull --rebase` before editing and again
  before pushing; edit only your task's rows and your own log entries; never undo another
  chat's entries; say in the execution log when you touch a shared file (`asv_interfaces`,
  `asv_description`, `extrinsics.yaml`, launch files, CI, `scripts/`).
- **Repo:** <https://github.com/arkoacharya/asv> (public), connected to Claude; CI green on the
  first push. Agents work on it directly: clone, branch per task, push.
- **Tests by package:** asv_common 32, vn200_driver 46, attitude_tf 4, oak_tools 39 (+1
  skipped without `depthai`), skeleton import tests 3, ctest wrappers 4. (Earlier chats quoted
  45 and 84; those counts used different counting; the numbers here are measured.)

---

## 6. Plan

| Phase | Goal | Exit criterion | Status |
| --- | --- | --- | --- |
| 0 | Repo foundation | Repo builds and tests in CI; memory and conventions in place; ROS on laptop and Jetson | doing (repo done; install and GitHub pending) |
| 1 | Sensors and time | A 10-minute drive recorded (MCAP) with every sensor on one PPS-disciplined clock, all topics at rate, diagnostics OK | doing |
| 2 | Move safely | RC takeover and a Jetson kill both stop the boat on the water; motor directions verified | todo |
| 3 | Know where we are | A recorded loop closes within 1 m; heading agrees with the Pixhawk within 2 deg; an injected GNSS jump does not move `odom` | todo |
| 4 | Identify and control | Station keeping wander <= 0.3 m and heading <= 3 deg RMS in the roughest water available; 40 N push recovered; square path within 0.3 m | todo |
| 5 | See | Replay finds every gate in ten recorded runs with no false gates | todo |
| 6 | Tasks | Each skill passes in simulation with randomized layouts, then on a mock course on water | todo |
| 7 | Compete | Full timed mock runs with randomized layouts | todo |

### Phase 0: repo foundation

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-001 | Repo skeleton, conventions, CI, memory file, agent instructions | repo root, `docs/`, `tools/` | done | 2026-11-27, merged onto the sensor commits |
| T-002 | `asv_common`: angles, geodesy + local tangent plane, StreamCache, tagged values | `src/asv_common` | done | 32 tests |
| T-003 | Get started: ROS 2 Jazzy on laptop + Jetson, repo on GitHub, build + tests + sim demo on both, connect GitHub to Claude | Apon | doing: GitHub done 2026-11-27; laptop + Jetson todo | `docs/GETTING_STARTED.md` steps 2-3 |
| T-004 | CI green on GitHub | `.github/workflows/ci.yaml` | done | 2026-11-27, first run: all steps pass |
| T-005 | Git documentation for the repo | Apon | todo | written from this file |
| T-006 | `check_config` (declared params, tagged values, list GUESS) | `asv_tools` | todo | needed before first water run |
| T-007 | Repo sync with every chat (P-01): unpushed console work recovered, viewer branch merged, colliding IDs renumbered, ID reservation rule + cross-branch check | repo, `tools/check_repo.py`, `docs/conventions.md` | done | 2026-12-21; E-029 |
| T-008 | Interface contracts v1 (P-02): Reference, ControlStatus, TrackedObject(Array), Health, SystemHealth, Event, FeatureState(Array), feature services | `asv_interfaces` | doing: v1 for the PoR path done; detections, gates, marina, skill actions when their features are built | fields added compatibly, never renamed |
| T-009 | Feature framework (P-03, P-05): registry, feature manager, leases, FeatureNode, client, CLI, system/boat/sim launch | `asv_system`, `asv_bringup` | done (sim); Jetson bring-up todo | D-022; `docs/architecture/FEATURES.md` |
| T-010 | Health model (P-04): Health from every FeatureNode, SystemHealth from the supervisor | `asv_system`, `asv_safety` | doing: Health + feature health done; SystemHealth aggregation with T-204 | |
| T-011 | Event log (P-06): `EventLog`, manager events; recorder and console view of events | `asv_system`, T-107, `asv_console` | doing: events published; recorder and console view todo | |
| T-012 | CI hardening (P-07): ruff in CI, heavy-dependency package rule; golden vectors for asv_common Python vs C++ | `.github/workflows/ci.yaml`, `docs/conventions.md` | doing: lint + rule done; golden vectors todo | |
| T-013 | Shared media core (P-08): one H.265 decode/record module for console and viewer; console ffmpeg start-up check | `asv_console`, `asv_viewer` | todo | E-026, E-027 |

### Phase 1: sensors and time

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-101 | VN-200 driver, attitude TF, probe, simulator; bring-up on the Jetson; publish and log **all** its data (add magnetometer output + topic) | `vn200_driver`, `attitude_tf` | doing: bench bring-up on the Jetson done 2026-11-29 (steps 0-2, 4); left: roll sign, outdoor INS/GNSS, bench bag, step 3 mount, step 5 water, HSI calibration | `docs/sensors/vn200.md` steps 0-5; D-004 note |
| T-102 | OAK-D LR: vendor driver config, monitor, horizon AE, probe, fake camera | `oak_tools`, `component_runner` | doing: host setup + probe PASS 2026-11-28 (depth 10 fps, C-012); depth accuracy, ROS checks, unplug test left | `docs/sensors/oak_d_lr.md` steps 2-5 |
| T-103 | UM982 driver + probe + simulator; PPS -> chrony; `gnss_main`/`gnss_aux` in URDF | `um982_driver`, `scripts/`, `asv_description` | doing: code + sim PASS; steps 1-2 PASS on the Jetson 2026-11-29 (E-015/E-016 fixed); left: PPS pin + overlay, step 3 (host, probe, antennas), PPS pin + overlay, steps 4-7, Pixhawk port (Phase 2) | `docs/sensors/um982.md`; C-005, D-018, D-019, C-015, C-016 |
| T-104 | Livox Mid-360: `livox_ros_driver2` config, upside-down mount in URDF, time sync, network | `asv_bringup`, `asv_description` | todo | C-004 |
| T-105 | MAVROS link to the Pixhawk, topics at rate, health | `pixhawk_tools`, `asv_bringup` (`mavros.launch.py`, `config/boat/{ardupilot_link,mavros,pixhawk}.yaml`), `scripts/setup_pixhawk_host.sh` | doing: code + sim + SITL PASS 2026-11-30; USB probe PASS on the bench 2026-12-10; USB link via relay sim PASS 2026-12-21; bench U0-U4 PASS over USB 2026-12-24; U6 (10 min) next | `docs/sensors/pixhawk.md`; D-020, C-018, C-020, E-020, E-021, E-030; Q-014, Q-021, Q-022, Q-026 |
| T-106 | Safety MCU firmware + bridge | `firmware/safety_mcu`, `safety_mcu_bridge` | todo | MCU choice open |
| T-107 | Always-on MCAP recorder (zstd) + bag index | `asv_bringup`, `data/bags.md` | todo | |
| T-108 | One `sensors.launch.py` with every sensor, `sim:=true` path | `asv_bringup`, `asv_sim` | todo | extends the existing launch |
| T-109 | Every sensor measured into `extrinsics.yaml` (`measured: true`) | `asv_bringup` | todo | needs the boat |
| T-111 | Heading study: VN-200 yaw and magnetic heading vs UM982 heading, thrusters off and on; analysis script; confirm or revise D-004 | `asv_tools`, water | todo (needs T-103) | `docs/sensors/vn200.md` "Heading study" |
| T-110 | Live viewer in the browser: colour, depth overlay, depth under cursor, probe box, health; timed recording (MP4 of the colour feed, ROS bags) | `asv_viewer` | done (sim); Jetson check todo (DDS setup, MP4 at 30 fps) | C-013, D-021; grows each phase |
| T-112 | Operator console: camera + detections, chart, navigation, missions + preflight, all parameters + panels + profiles, processes, recording, logs; lease, run lock, audit | `asv_console`, `asv_bringup/config/{missions,course}`, `console.launch.py` | done (sim, ROS node vs sensor sims); Jetson bring-up todo | C-017; README bring-up steps 2-7 |

### Phase 2: move safely

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-201 | ArduPilot parameter baseline: OmniX, MANUAL, override timeout, RCx_OPTION=46, failsafes | `asv_bringup/config/boat/` | todo | C-002 |
| T-202 | `param_guard` + `preflight` | `asv_tools` | todo | C-007 |
| T-203 | `actuator_gate`: only writer of RC override; stale -> neutral; latch after takeover; shadow mode | `asv_control`, `pixhawk_tools` (`control_switch.lua`) | doing: sim-verified with the real firmware 2026-12-24; on the real Pixhawk 2026-12-25: engage, nudge forward, takeover during a nudge PASS; thruster corners (T-208) and FlySky presets (T-207) next | C-002, PLAN.md feature 2 |
| T-204 | Supervisor, minimal: health aggregation -> STOP | `asv_safety` | todo | |
| T-205 | Collision guard (LiDAR) | `asv_safety` | todo | |
| T-206 | Geofence | `asv_safety` | todo | |
| T-207 | ELRS failsafe test: transmitter off -> ArduPilot RC failsafe | Pixhawk + RC | todo | C-002 |
| T-208 | Motor Test on water: OmniX order, directions, thrust signs | Pixhawk | todo | |

### Phase 3: know where we are

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-301 | `gnss_frontend` | `asv_localization` | todo | D-006 |
| T-302 | EKF configs (odom, map) | `asv_localization/config` | todo | D-007 |
| T-303 | `localization_monitor` | `asv_localization` | todo | |
| T-304 | Datum: `SetDatum`, `/localization/datum` | `asv_localization` | todo | D-005 |
| T-305 | Replay harness v1 + first fixtures | `asv_tools` | todo | |

### Phase 4: identify and control

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-401 | System ID on water: bollard, coast-down, steps -> M, D, thrust maps (tagged) | water + `asv_tools` | todo | replaces GUESS in the study |
| T-402 | Wave estimator | `asv_control` | todo | |
| T-403 | Wave filter (SMOOTH / STIFF) + disturbance observer | `asv_control` | doing: sim-verified 2026-12-24 (branch `feat/F-01-hold-heading-lock`); water next | C-008, D-024 |
| T-404 | Cascade DP controller | `asv_control` | doing: sim-verified 2026-12-24 (same branch); position and heading holds independent | C-008, D-023, D-025 |
| T-405 | Allocator (heading priority, deadband, slew) | `asv_control` | doing: sim-verified 2026-12-24 (heading priority, slew; deadband compensation not yet) | C-021 |
| T-406 | `dp_control_node`; shadow mode on water, then live | `asv_control` | doing: node sim-verified 2026-12-24 (`/control/dp_controller`, feature `hold_fast`); Jetson timing check and shadow on water next | D-023 |
| T-407 | Reference generator (hold, path, orbit, loop) | `asv_guidance` | doing: hold + path + heading lock (F-41) sim-verified 2026-12-24 (same branch); orbit, loop todo | D-025, E-031, Q-027 |
| T-408 | Setpoint bridge (rate-limited map -> odom) | `asv_guidance` | todo | |
| T-409 | Landmark-relative pose | `asv_guidance` | todo | |
| T-410 | Simulation boat model from T-401 | `asv_sim` | todo | |
| T-412 | Auto-hold: station keeping whenever the boat should be still; hold margin, overpowered and re-anchor reports | `asv_guidance` (`/guidance/auto_hold`, reference generator) | doing: sim-verified 2026-12-24 (branch `feat/F-01-hold-heading-lock`); boat needs T-203 | D-026, E-033, Q-028 |
| T-413 | Console Hold view: hold here / release / re-anchor, auto-hold switch, margin plot, controller read-out, readiness lines; push pad on the simulator | `asv_console` (`core/hold.py`, `core/sim_hold.py`, `web/views/hold.js`), `GuidanceStatus` fields | doing: sim-verified 2026-12-24 (branch, `sim_e2e.py` section 8); boat needs T-203 + feature 1 | C-022, E-034 |
| T-414 | Vehicle view: thruster output pins and directions on the OmniX top view, spin test per thruster (ArduPilot Motor Test) with the wiring solver, transmitter mapping with live sticks and Detect, Apply to the Pixhawk (write, reboot, read back), save/load/reset; the only place the mapping is set (PLAN.md feature 3 step 1) | `asv_console` (`core/vehicle.py`, `core/sim_vehicle.py`, `web/views/vehicle.js`), `asv_common.vehicle`, `pixhawk_tools.autopilot`, `asv_bringup/config/boat/vehicle.yaml` | doing: sim-verified + SITL 2026-12-25 (branch, merged with `main`'s T-203: the gate reads the mapping); boat: section 13 | D-028, C-023, E-036, E-040, Q-029 |
| T-411 | `sysid` tool | `asv_tools` | todo | |

### Phase 5: see

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-501 | Data collection and labelling (manifests) | `data/` | todo | from Phase 3-4 runs |
| T-502 | `detector_trt`; recall raw vs H.265 | `asv_perception` | todo | E-003 |
| T-503 | `beacon_classifier` | `asv_perception` | todo | C-006 |
| T-504 | `camera_ranging` + on-water pitch calibration | `asv_perception` | todo | |
| T-505 | `lidar_pipeline` | `asv_perception` | todo | C-004 |
| T-506 | Tracker | `asv_world_model` | todo | C-006, Q-013 |
| T-507 | Semantic map | `asv_world_model` | todo | |
| T-508 | Costmap layers | `asv_world_model` | todo | |
| T-509 | Dataset export | `asv_tools` | todo | |

### Phase 6: tasks

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-601 | Passage planner | `asv_planning` | todo | C-001 |
| T-602 | Nav2 Smac config | `asv_planning` | todo | C-003 |
| T-603 | `PassGates` (Task 1) | `asv_skills` | todo | |
| T-604 | `TransitChannel` (Task 2) | `asv_skills` | todo | |
| T-605 | `SurveyField` (Task 2) | `asv_skills` | todo | |
| T-606 | `Orbit` (Task 2) | `asv_skills` | todo | |
| T-607 | `SpeedLoop` (Task 3) | `asv_skills` | todo | |
| T-608 | `Dock` (Task 5) | `asv_skills` | todo | Q-004 |
| T-609 | Course generator + referees | `asv_sim` | todo | C-007 |

### Phase 7: compete

| ID | Task | Where | Status | Notes |
| --- | --- | --- | --- | --- |
| T-701 | BT executive + tier trees | `asv_mission` | todo | D-014 |
| T-702 | Time-budget manager | `asv_mission` | todo | |
| T-703 | Run-start gate + TaskAttempt heartbeat | `asv_mission` | todo | |
| T-704 | Reporter | `asv_comms` | todo | Q-003 |
| T-705 | Zenoh bridge allowlist | `asv_comms` | todo | D-016 |
| T-706 | Mock competition runs | water | todo | |

---

## 7. Decision log

Standing decisions. Each was argued against alternatives; details in the architecture doc or
the linked study.

### D-001 · ROS 2 Jazzy on Ubuntu 24.04 / JetPack 7.2
2026-10-13. Alternatives: Humble on JetPack 6 (Ubuntu 22.04, older OS), ROS 1 (end of life).
Why: native distro of the Jetson's OS, supported to May 2029, pairs with Gazebo Harmonic.

### D-002 · Pixhawk mixes and fails safe; the Jetson sends RC overrides in MANUAL at 50 Hz
2026-10-13. Alternatives: GUIDED-mode velocity setpoints (ArduPilot's own loops between our
controller and the thrusters; less control over wave rejection), Jetson driving ESCs directly
(loses hardware RC takeover and failsafes). Why: keep ArduPilot's proven RC takeover, failsafes
and OmniX mixer; our controller owns the dynamics.

### D-003 · Four T200s in the OmniX layout
2026-10. Alternatives: differential thrust (no sway, so docking and station keeping fight the
hull), Omni3. Why: holonomic control for docking and dynamic positioning.

### D-004 · Heading only from the UM982's two antennas
2026-10-13. Alternative: VN-200 magnetometer/INS heading. Why: magnetometer disturbed by
thruster currents; INS heading unobservable at low speed. Roll and pitch from the VN-200 are excellent.
Note 2026-11-28 (Apon): D-004 is a *fusion* decision, not a data decision. The VN-200's yaw is
still published (in `/vn200/imu`, variance inflated by `trust_yaw: false`) and logged; the
magnetometer will be added as a topic. Decide with logged data: VN-200 yaw vs UM982 heading,
thrusters off and on. If the data contradicts D-004, revise it. Done in the driver
2026-11-28: `/vn200/mag` + `/vn200/mag_uncompensated` at 50 Hz (in the INS output, not the
200 Hz packet; argued in `docs/sensors/vn200.md`); the study itself is T-111.

### D-005 · REP-105 frames, datum at the first good fix, one local tangent plane
2026-10-13. Alternatives: UTM; pre-surveyed datum. Why: course assigned late; one projection
(`asv_common::LocalTangentPlane`) avoids mismatches; roll/pitch only in `base_footprint -> base_link`.

### D-006 · Our own `gnss_frontend` instead of `navsat_transform`
2026-10-13. Why: explicit lever arm, epoch timing and heading conventions; the node is small.

### D-007 · Two `robot_localization` EKFs
2026-10-13. Odom EKF without GNSS position (smooth), map EKF with it (`map -> odom`). Why: GNSS
jumps only ever move `map -> odom`, never the frame control and perception use.

### D-008 · Our own VN-200 driver
2026-10-13 (VN-200 chat). Alternative: `dawonn/vectornav` (right-forward-up body frame,
arrival-time stamps). Why: REP-103 frame, lower-envelope timestamps (~2 us error vs ~1 ms),
verified configuration, simulator. Doc: `docs/sensors/vn200.md`.

### D-009 · OAK-D LR through the Luxonis driver, run by `component_runner`, colour as H.265
2026-11-27 (OAK chat). Alternative: our own DepthAI node. Why: vendor handles device, firmware
and calibration; H.265 makes the log identical to what the detector sees; URDF owns frames;
horizon-band auto-exposure. Doc: `docs/sensors/oak_d_lr.md`.

### D-010 · One YOLO TensorRT FP16 engine on the Orin GPU with horizon-band tiling
2026-10-13. Alternatives: the camera's on-device network (too small for tiled full resolution),
several models. Why: pixels on target decide detection range; one engine fits the 8 GB budget.

### D-011 · Fusion in the tracker ("see once, remember always")
2026-10-13. Each sensor gives independent measurements; tracks carry class beliefs; tasks read
the map, never single frames. Refined by C-006.

### D-012 · One 3-DOF DP controller for holding and for path following
2026-10-13. Alternatives: line-of-sight heading control for paths + separate hold controller;
PID that fights every wave. Redesigned by C-008.

### D-013 · Geometry-first task primitives; Nav2 for transits
2026-10-13. Refined by C-001 (passage planner) and C-003 (MPPI deferred).

### D-014 · BehaviorTree.CPP v4 + Groot2; skills are action servers
2026-10-13. Alternatives: SMACH/FlexBE state machines, py_trees. Why: Nav2-native, reactive
fallbacks, live monitoring in Groot2.

### D-015 · Layered safety in an isolated process
2026-10-13. Hardware e-stop -> override timeout -> actuator gate -> collision guard ->
geofence -> supervisor with degraded modes decided in advance.

### D-016 · Cyclone DDS on board; zenoh bridge with an allowlist to shore
2026-10-13. Why: DDS discovery over a lossy Wi-Fi link is unstable.

### D-017 · One memory file in the repo, mirrored to the Project
2026-11-27. Alternatives: separate plan/decision/log files (more files for every agent to
read and keep consistent); only claude.ai memory (invisible to git and to other tools); GitHub
issues/projects (not readable by chats without GitHub). Why: one read gives any agent the whole
state; git history shows every change; `tools/check_repo.py` keeps IDs consistent; the archive
keeps it short.

### D-018 · Our own UM982 driver: binary logs, GNSS-epoch stamps, C-005 heading rules
2026-11-29 (T-103). Alternatives: `nmea_navsat_driver` (no sigmas, no heading quality,
arrival stamps), community UM982 drivers (NMEA/ASCII, arrival stamps, no baseline check).
Why: the heading rules (NARROW_INT + baseline length) and epoch timestamps are what make the
sensor safe to fuse. Binary BESTNAV + UNIHEADING + RECTIME (CRC32, fixed layouts checked
against real captures); stamps at the GNSS epoch, mapped into host time only while the host is
not disciplined (|offset| > 20 ms); the driver owns its port's logs, `MODE ROVER UAV`, PPS and
the heading length, written only on change and saved only when verified. Doc: `docs/sensors/um982.md`.

### D-019 · GNSS time through chrony: SHM from our driver + PPS locked to it
2026-11-29 (T-103). Alternatives: systemd-timesyncd (no refclocks), gpsd (needs our serial
port), PPS numbered by network NTP (no internet on the water). Why: no extra daemon and no
network; without PPS the SHM source alone keeps the clock within a few ms. `refclock SHM
0:perm=0666 refid GNSS` + `refclock PPS /dev/ppsN lock GNSS prefer` (PPS line only once
the UM982's pps-gpio device exists, found by name); `scripts/setup_um982_time.sh`. PPS input: header GPIO via pps-gpio (pin
pin 7 = PAC.06, `scripts/setup_um982_pps.sh`, Q-016).

### D-020 · Pixhawk link: Ethernet UDP, MAVROS with an allowlist, the Jetson as the only GCS
2026-11-30 (T-105). Transport alternatives: TELEM2 UART at 921600 (simple, 115 kB/s, one
client: kept as the tested fallback, `link:=serial`), USB (resets with the Jetson, back-feeds
5 V: setup/bench only). Chosen: Ethernet, UDP (a stale override is worse than a lost one; TCP
would block behind a lost segment). Pixhawk `NET_P1` = UDP client -> Jetson
192.168.144.10:14550 (MAVROS; sends from boot), `NET_P2` = UDP server :14560 (probe, bench
GCS while MAVROS runs). Bridge alternatives: ArduPilot DDS (needs micro-ROS agent, younger,
its control topics bypass the gate design), own pymavlink node (re-implements timesync,
commands; Python on the control path). Chosen: MAVROS (D-002) with denylist `*` + allowlist
`sys_status, sys_time, command, rc_io, imu, global_position, home_position`: no plugin that
can move the boat outside the gate. IDs: MAVROS 245/191, probe 245/194, `MAV_GCS_SYSID 245`
(alternative MAVROS = 255 would let a laptop QGC drive and keep the GCS-failsafe timer alive
for a dead Jetson). Rates: requested by `pixhawk_monitor` with `SET_MESSAGE_INTERVAL` and
re-requested below 60 % of plan (alternatives: MAVn_ parameters (group-wise, the MAVn index of
a network port depends on how many serial ports run MAVLink), REQUEST_DATA_STREAM
(deprecated)); ArduPilot 4.7 forgets requests at reboot, the monitor recovers in ~10 s
(measured in sim). `RC_OVERRIDE_TIME 0.5` written by the link baseline (architecture safety
layer 2; T-201 owns tuning). Doc: `docs/sensors/pixhawk.md`.

### D-021 · Full-size raw images over ROS: Cyclone with a 32 MB receive buffer, set up per host
2026-12-11 (T-110, E-025). Alternatives: Fast DDS tuned (larger shared-memory segments or
data-sharing: needs XML per process and bounded types for zero-copy, against D-016); compress
before ROS (H.265 mode exists, Apon moved to raw because of it); put the viewer/recorder in the
camera's process (C++, intra-process: a rewrite of the viewer, and every other consumer keeps
the problem); reliable QoS (the driver publishes best-effort; resending 6.9 MB frames adds
latency). Chosen: Cyclone (D-016) + `src/asv_bringup/config/cyclonedds.xml`
(`SocketReceiveBufferSize max="32MB"`, `min` left default: a `min` above the OS limit stops
every node from starting, tested) + `net.core.rmem_max=33554432`, both installed by
`scripts/setup_dds_host.sh` (config copied to `/etc/asv/`, so a moved repo cannot break node
start). Measured (sandbox, normal user, 30 Hz, 1920x1200 bgr8): 30.1 of 30 frames/s received;
viewer MP4 300/300 frames, 0 dropped. The viewer warns on its page when the setup is missing
(`asv_viewer/core/transport.py`). Systemd services must set `RMW_IMPLEMENTATION` and
`CYCLONEDDS_URI` themselves.

---

### D-022 · Features run only when a task needs them: lifecycle nodes + a lease-based feature manager
2026-12-21 (feature-integration chat, asked by Apon: "only when the required task will call it,
otherwise the feature won't get activated"). Every capability is a feature in
`asv_bringup/config/features.yaml` (plan ID, nodes, `requires` incl. `any_of`, status,
resources). Feature nodes are lifecycle nodes on `asv_system` `FeatureNode`, configured at boot
(heavy setup once) and **activated only while a task holds a lease** (directly or as a
dependency); leases expire unless renewed (a crashed task cannot keep features running);
activation is dependency-ordered, budget-checked (GPU MB, CPU cores), health-gated (a node must
report OK after activation), and profile-checked (boat: bench-verified or better, so C-007's
proven-only rule now holds at run time too); idle features linger 3 s then deactivate,
dependants first; failures restart up to 2 times while needed. Alternatives: everything always
on (CPU/GPU contention on the Orin Nano, heat, idle failure sources), processes launched per task
(seconds per start, respawn races E-002), an `enabled` parameter per node (no states, order or
proof), the BT driving lifecycles itself (every tree re-implements order, sharing and expiry).
Doc: `docs/architecture/FEATURES.md`; package `asv_system`.

### D-023 · Control and guidance in Python (numpy), not C++
2026-12-24 (feature-integration chat; PLAN.md feature 4 asked to settle it at review). The
skeletons of `asv_control`, `asv_guidance` and `asv_sim` were C++; the code is Python
(`ament_python`). Alternative: C++ for determinism. Criteria, robustness first: the node, the
closed-loop tests and the studies share one implementation, so what is tested is what runs;
50 Hz needs one controller step of ~100 us (measured 104 us controller, 5 us guidance on the
sandbox's x86; expect 3-4x on the Orin Nano, ~2 % of 20 ms); the real risk is period jitter (GC,
executor), not mean time. Decision: Python now; the Jetson timing check (section 13) decides
whether the core moves to C++ behind the same interface. Affects `asv_control`, `asv_guidance`.

### D-024 · Disturbance observer: world frame while the heading is free, body frame otherwise
2026-12-24 (feature-integration chat). Found when the position-only hold was tested (E-032): a
body-frame observer lags a world-fixed push on a spinning hull (0.36 m RMS at 23 deg/s). Measured
both frames: world gives 0.12-0.13 m at 10-37 deg/s but worsens a 20 m square (0.12 -> 0.14 m at
0.8 m/s, 0.27 -> 0.37 m at 1.5 m/s), because on a path the estimate also carries hull-fixed
model error that turns with the hull. Modelling that error needs hull numbers we lack (T-401).
Decision: `dob_frame: auto` (world only while the heading is FREE); the state is rotated at a
frame change, so no jump; at a fixed heading the frames are identical, so C-008's evidence holds.
Table in `src/asv_control/README.md`. Revisit after T-401.

### D-025 · Heading lock (F-41): plan-based on paths, history with hysteresis in holds, normal gains
2026-12-21/24 (feature-integration chat; Apon: lock a heading that stays the same for more than
10 s, then unlock and change). On a path the lock is decided from the plan (rest of the leg >= 10 s
at the planned speed, boat settled 1 s), unlocks into TURNING before a corner (half the turn at
25 deg/s plus 1 s), breaks on a push (> 12 deg for 1 s), survives re-plans within 3 deg or 1 m
sideways. In a hold: 10 s of history inside a hysteresis band (8 deg, 8 deg/s), settled (5 deg,
4 deg/s) at the end; alternatives were a wider settle band (could lock an unsettled boat) or the
tight band throughout (measured: wave spikes reset the history; the ROS run missed its lock 1 in
3; with hysteresis 16/16 seeds lock at 10.0 s). Heading gains kpsi 1.5 -> 2.4, kr 4 -> 5; the
lock profile equals the normal one (lock_*_scale 1.0, lock_ki 0): the study found no gain from
stiffer locked gains and a worse worst case with an integral. The lock's value is the frozen
reference under re-planning (yaw-rate RMS -45 to -50 %, after E-033). Study: `tools/studies/heading_lock/`;
design: `src/asv_guidance/README.md`.

### D-026 · Auto-hold and the hold margin (T-412)
2026-12-24 (feature-integration chat; Apon: hold "autonomously (and also manually) selected whenever
this feature can help, specifically during station-keeping ... stay within the margin and recover
position if pushed a lot"). Auto-hold is a boot feature (`/guidance/auto_hold`) that leases
station_keep as holder `auto_hold` when it is enabled, autonomy is engaged, odometry is fresh and
no other holder has a motion feature for 1 s, and steps aside (cancel, release) the moment one does,
or a goal runs that is not its own. Alternatives: only the BT executive decides (T-701: does not
exist; every tree would have to cover every pause), the feature manager leases a default skill
(policy inside the mechanism; cannot tell "no task" from "a task that does not move"). Chosen: the
boot feature as a safety net under the executive. Margin: radius per hold (1.0 m default, TEAM),
decided on a 1 s low-passed distance (wave orbits are not pushes) with 0.2 m hysteresis; overpowered
= outside and not closing in by 0.2 m for 10 s (window follows the peak); way back limited to
0.8 m/s (the observer still cancels the push in full); beyond 10 m the hold re-anchors where the
push ended instead of crossing a course blind (no collision guard yet, T-205), after braking 4 s
so the observer forgets the ended push (re-anchoring earlier fired repeatedly or overshot 1.8 m;
tested). On the boat: `enabled: false`, engage from `/control/autonomy_engaged` (the gate, T-203),
so a takeover always wins. Design: `src/asv_guidance/README.md`.

### D-028 · The vehicle mapping: one file written only by the console's Vehicle view, the Pixhawk written from it and compared (T-414)
2026-12-25 (feature-integration chat; PLAN.md feature 3, step 1). Apon: "this panel must be the
only place this mapping is set. Remove or redirect any other code that sets it." Alternatives
(console README "Design decisions"): the Pixhawk's parameters only (any tool, params file or
radio calibration changes them silently, and nodes cannot read parameters, C-018); a file only
(the Pixhawk may do something else, unseen); a `pixhawk_config` ROS node owning the link
(PLAN.md: a node, interfaces and a second home for the rules; it can wrap `pixhawk_tools.autopilot`
later). Chosen: the model `asv_common.vehicle`; `~/asv_data/vehicle/active.yaml` written only
after Apply has written, rebooted and read back; `asv_bringup/config/boat/vehicle.yaml` the
design default. Per corner: output pin, direction (`SERVOn_REVERSED`), label and a spin-check
stamp (void when its output, direction or PWM range changes); the motor number IS the corner
(OmniX factors), never set per thruster. RC: steering = `RCMAP_ROLL`, throttle =
`RCMAP_THROTTLE`, sideways = `RCMAP_YAW`, mode = `MODE_CH` (0 none), takeover `RCn_OPTION 46`,
arm 153, one function per channel; sticks reversed on the Pixhawk (the gate reverses its
overrides the same way, `stick_pwm`), switches only on the transmitter (control_switch.lua reads
raw PWM). Fixed with the mapping: `FRAME_CLASS 2`, `FRAME_TYPE 2`, `PILOT_STEER_TYPE 3` (E-036),
`MANUAL_STR_EXPO 0`; other outputs carrying a motor or drive function are cleared; every Apply
that changed something reboots (RCMAP is RebootRequired; the script reads the mapping at boot).
Readers: pixhawk_monitor (takeover channel), pixhawk_probe (read-only check), pixhawk_sim
(`--vehicle`), the gate T-203 (channels, reversal, calibration; since 2026-12-25 it reads them from the
applied mapping; it should also refuse to engage when the Pixhawk differs: still to do).
Amended 2026-12-25 (merge with T-203): `PILOT_STEER_TYPE` is written only by the mapping; the link baseline
(`ardupilot_link.yaml` hazard) and `control_switch` check it. Tests: asv_common `test_vehicle.py` (74, incl. 24 wirings x 16 direction sets
and 12 SITL output cases), pixhawk_tools `test_autopilot.py`, asv_console `test_vehicle_panel.py`.

## 8. Plan changes

Changes to the architecture of 2026-10-13 or to an earlier decision. Newest last.

### C-001 · Side-constrained passage planner for Tasks 1-2
2026-11-21 (rx26 review). A* over a topology graph where ray-crossing parity enforces which
side of each buoy the path passes (red on port), with receding-horizon replanning. Why: a
costmap planner cannot express "pass between and on the correct side". Affects `asv_planning`.

### C-002 · RC override switch, takeover latch, ELRS failsafe check
2026-11-21 (rx26 review). A transmitter switch (RCx_OPTION=46, RC Override Enable) lets the
safety pilot disable Jetson overrides instantly; the actuator gate latches after an RC takeover
until the operator re-enables autonomy; the ELRS receiver's failsafe must be detected by
ArduPilot, proven by a transmitter-off test (T-207). Affects `asv_control` (gate), T-201.

Amended 2026-12-24 (T-203, Apon: "when it's pushed back to jetson even if it's arm it should not drive"):
the switch is strict in both directions and enforced on the Pixhawk by `control_switch.lua`; a silent Jetson
means stopped, no longer "the transmitter has control again". Re-enabling = moving channel 6 from low to high
(or the engage service); old tasks are ended by the feature manager and block engaging while they command.
Transmitter off: nobody drives (competition, handbook 5.3) or the Jetson may (practice mode, `SCR_USER1 1`).

### C-003 · MPPI deferred
2026-11-21. Nav2 Smac + our guidance and DP controller cover path following; MPPI's omni model
adds a tuning burden. Revisit only if moving obstacles need it.

### C-004 · Mid-360 mounted upside down
2026-11 (hardware). The flip lives in the URDF (`extrinsics.yaml`), not in driver settings, so
every consumer sees a normal cloud. Affects T-104, `lidar_pipeline`.

### C-005 · UM982 rules
2026-11-21. Heading is used only at NARROW_INT; baseline LENGTH from UNIHEADINGA is checked
against the measured baseline; sigmas come from the receiver; fixes stamped at the GNSS epoch;
PPS disciplines the Jetson clock through chrony. Affects `um982_driver`, `gnss_frontend`.

### C-006 · Perception and tracker defences
2026-11-21. Beacon classifier abstains below ~8 px and votes per track; camera and LiDAR
objects are pre-associated in the body frame before tracking; IMM-EKF tracker with Hungarian
assignment and Mahalanobis gating; visibility-aware existence (out of view is not absence).

### C-007 · Engineering rules adopted from rx26_asv
2026-11-21. ROS-free cores; StreamCache for every input; declared parameters + `check_config`;
ArduPilot parameter baseline + `param_guard` + `preflight`; shadow mode; simulation referees;
replay fixtures; proven-only boat launch; hull numbers tagged MEASURED/TEAM/SPEC/GUESS;
reporter semantics (heartbeat = latest-wins slot, reports = FIFO with receipts and dedupe).
Where: `docs/conventions.md`, `asv_common`, `asv_tools`, `asv_comms`.

### C-008 · DP redesign from the station-keeping study
2026-11-27. Study: `tools/studies/dp_station_keeping/`. Changes to the architecture's control
section: (1) fused navigation (IMU + Doppler + GNSS), never raw coordinates; (2) controller in
`odom`, map setpoints through a rate-limited bridge; (3) accelerometer disturbance observer;
(4) model-based LF/WF wave filter with presets SMOOTH (sigma_LF 0.4) and STIFF (bypass);
(5) heading loop with priority in allocation, deadband compensation, slew limits;
(6) landmark-relative mode; (7) path guidance with monotone windowed progress, XTE-scaled
speed, capped pull-back; (8) weathervaning off by default. Evidence (model, medians of 3 seeds):
wander 0.45 m GNSS-only -> 0.16 m fused -> 0.06 m landmark; GNSS-jump shift 0.54 -> 0.19 m;
thrust 13/19 % -> 10/13 % with the wave filter; absolute error 1.1-1.4 m for any GNSS-based
variant. Starting gains `kp_pos 0.7, kv 1.8, kpsi 1.5, kr 4.0, dob_wc 0.8, wf_sig_lf 0.4` (GUESS model).

### C-009 · OAK-D LR numbers replace OAK-D
2026-11-27 (OAK chat). f = 1104 px at 1920 px (82 deg HFOV); 15 cm baseline: stereo is the
strong range cue to ~15 m (was ~12 m); A-0 buoy ~11 px at 20 m; camera driver in its own
process; frame `oak_rgb_camera_optical_frame`. Measured on our unit 2026-11-28 (MEASURED):
fx 1142.5 px, HFOV 80.1 deg (slightly narrower than assumed); A-0 buoy 11.6 px at 20 m.
Depth rate changed by C-012.

### C-010 · ROS natively on the Jetson; Docker for CI and laptops only
Recorded 2026-11-27 (driver chats install ROS natively: `scripts/install_ros2_jazzy.sh`).
Replaces "everything in one Docker image". Why: direct access to serial, USB, GPIO/PPS,
CUDA/TensorRT and real-time priorities without container plumbing; CI still uses the official
ROS image (`docker/Dockerfile.dev`, `.github/workflows/ci.yaml`).

### C-011 · Repository layout convention
2026-11-27. `src/asv_drivers/` is a folder of per-device packages; each other layer is one
package with one subfolder per node; new `asv_common`; `tools/` for repo checks and studies;
this file and `CLAUDE.md` at the root. Details: `docs/conventions.md` section 1.

### C-014 · OAK-D LR depth: decimation filter off, depth aligned at 1920x1200
2026-11-28, from the A/B in E-010. Alternatives: keep the filter (4 fps, 2.6 s: unusable);
decimation factor 2 (960x600; the filter itself is the slow part, coarser image); align depth
to a smaller colour output (gives 1280x800 cheaply but needs a driver code change). Chosen:
filter off; depth 1920x1200 (4.6 MB, ~46 MB/s over a 10 Gbit/s link), 9.9 Hz, 234 ms, same
fill; matching still at 1280x800 so precision is unchanged. Cost: data volume; if logging
size matters, record depth at a lower rate. Monitor `age_warn_ms` 300.

### C-013 · Operator viewer: our own browser viewer (`asv_viewer`)
2026-11-28, asked by Apon (needed on the bench and in competition). Alternatives: RViz2 on
the laptop (needs ROS + DDS over Wi-Fi, against D-016; no depth readout), Foxglove (app and
account, needs a converter for our H.265 packets, third-party dependency at the event). Chosen:
a small HTTP server on the Jetson (standard library) streaming downscaled MJPEG, with JSON
endpoints for depth at a point and status; any browser, bandwidth capped on the boat. RViz
stays the development tool. Grows with the stack: detections, tracks, map, task, health. In
competition it will show the detector's annotated reduced image, so the full H.265 stream is
not decoded twice. `oak.launch.py viewer:=true`.

### C-012 · OAK-D LR depth at 10 fps (was 15)
2026-11-28, from probe measurements on our unit (E-007). At 1280x800 + subpixel + LR check +
post-filters + alignment to 1920x1200 the stereo engine tops out between 12 and 15 fps; at 15
it is saturated and depth arrives 391-454 ms late. Options measured: 10 fps (155 ms), 12 fps
(157 ms), 960x600 @ 15 fps (116 ms). Chosen 1280x800 @ 10 fps: keeps range precision (960x600
costs ~33 %), ~30 % headroom against heat/firmware changes; ranging is per detection and
matched by timestamp, so fewer depth frames cost little. Changed: `config/boat/oak.yaml`
(`stereo.i_fps 10`, monitor `expected_hz [30, 10]`, `age_error_ms 400`), probe defaults
(`--depth-fps 10`, depth latency warn 220 / fail 300 ms), `docs/sensors/oak_d_lr.md`.

### C-015 · Pixhawk UM982 port: `GPS_AUTO_CONFIG 0`, COM2 set up once from the Jetson
2026-11-29 (T-103, plan; checked in Phase 2). ArduPilot's Unicore driver (master 2026-11) with
auto-config on sends every 15 s `MODE MOVINGBASE`, `CONFIG HEADING FIXLENGTH`, `CONFIG
UNDULATION AUTO`, log requests, and `SAVECONFIG` once: receiver-wide settings that would fight
our driver's. Plan: `GPS1_TYPE 25`, `GPS_AUTO_CONFIG 0`, COM2 at 230400 with `AGRICA` +
`UNIHEADINGA` at 5 Hz written once with `um982_probe --send`. Affects T-201, T-103 step 8.

### C-016 · Per-entry `measured:` in extrinsics.yaml; UM982 antenna frames
2026-11-29 (T-103). `gnss_main` (ANT1) and `gnss_aux` (ANT2) added (GUESS placeholders, 1.0 m
fore-aft baseline) with their own `measured: false`, which overrides the file-level flag; the
URDF adds the frames when present; `um982.launch.py` passes the baseline length only when both
are measured. The VN-200 launch still uses the file-level flag (unchanged).

### C-017 · Operator console (`asv_console`) and the console-executive contract
2026-11-30 (T-112, asked by Apon: "a super console to control and set parameters, see the feed
and detections, GNSS and IMU, run missions from their files"). Extends C-013: the bench viewer
(`asv_viewer`, port 8080) stays a read-only depth tool; the console is a separate package
(port 8090) because it has a command surface, and a viewer without one is worth keeping.
Alternatives: rosbridge + roslibjs (exposes every topic to the Wi-Fi, publishing included:
`/mavros/rc/override` one typo away; no lease or run lock), Foxglove (app + H.265 converter,
generic panels, no rules), Team Inspiration's two-half design (rx26 `crusader_groundstation`:
boat TCP bridge + Python app on the laptop; strong rules, but a laptop install). Chosen: our own
standard-library HTTP server on the Jetson, Server-Sent Events down (latest-wins state frames,
in-order logs with replay, 1 s ping) and allowlisted POST operations up, MJPEG images rendered
on the boat with detections drawn on their own frame. Rules enforced on the boat: one operator
holds a 10 s control lease; **competition mode run lock**: while a mission runs or the gate is
active, every operation is refused, abort included (handbook 5.3: no control information in
autonomous mode; stopping = RC takeover switch / wireless e-stop); no thruster or setpoint
operation exists at all; protected processes start but never stop from the console; safety
nodes' parameters are read-only; every operation goes to `audit.jsonl`, every recording gets a
`console.json`, every run a `runs/<run_id>.json`. Parameters come from each node's own
descriptors (new parameters appear by themselves); curated panels (`config/panels.yaml`) name
candidate parameter names. Missions are YAML manifests with typed parameters, requirements
(status tiles) and a manual checklist; the console resolves them into one
`asv_interfaces/RunMission` goal on `/mission/run` (+ `/mission/status`, `/mission/abort`,
`/mission/release_run_start`), so the executive (T-701) never parses YAML. A ROS-free
simulator inside the package runs the same page and rules on any laptop. Affects T-701 (must
serve that action), T-107 (always-on recorder is separate), every future node (declare
parameters with ranges; publish status the console can read, or JSON on `/console/telemetry`).
Amended 2026-12-24 by C-022: the console may ask the boat to hold where it is (a station_keep
lease and one hold goal); it still has no thruster, setpoint or joystick operation.
Amended 2026-12-25 by C-023: the Vehicle view may spin one thruster with ArduPilot's Motor Test
(bench rules there).

### C-018 · ArduPilot parameters over the tools port, not through MAVROS
2026-11-30 (T-105, from E-020). MAVROS's param plugin is not loaded: it downloads all ~1300
parameters at every connect and ArduPilot slows every stream on that port 4x meanwhile. Reading
and writing ArduPilot parameters (probe, `param_guard` T-202, `preflight`) goes over the tools
port (NET_P2) with pymavlink (`pixhawk_tools/mavio.py`), where a download slows only that port.
Affects T-202 (was planned on MAVROS's param services) and T-201 (baseline applied by the probe
mechanism, extended from `ardupilot_link.yaml`).


### D-027 · Camera for competition: H.265 on the camera, 5 Gbps USB, one recovery path
2026-12-25 (T-102, viewer chat). Stub reserving the ID; full entry follows on `feat/T-102-camera-solid`.

---

### C-019 · Platform sprint before features (T-007..T-013)
2026-12-21 (architecture review, Project doc `claude/feature-integration.md`). The repo was
drivers (18.5 k lines) and operator tools (10 k) with empty autonomy layers; ~40 features would
cut across layers with no contracts, no activation model, no health model and no event log.
Before features: sync the repo (T-007), interface contracts v1 (T-008), feature framework
(T-009, D-022), health (T-010), events (T-011), CI lint and the heavy-dependency package rule
(T-012), shared media core (T-013, can wait). Layer packages stay the unit of code; the feature
registry is the unit of planning and switching. Alternative argued: one package per feature
(features share maths and state: duplication or cross-imports).

### C-020 · Pixhawk link over USB through `pixhawk_relay` (supersedes D-020's transport for now)
2026-12-21 (T-105, Pixhawk chat). Bench 2026-12-10: Ethernet `Link detected: no` with the
home-made cable (Q-026); USB passed every probe check. Apon: "I wanna establish the mavlink
connection by usb". `link.type: usb` (`/dev/asv/pixhawk`, udev by serial number). MAVROS does
not open the tty: `pixhawk_relay` does (TIOCEXCL), cuts whole MAVLink frames and exchanges them
with MAVROS over UDP 127.0.0.1:14555 <-> 14556 (fixed peers, strangers dropped), and reopens the
device 0.2 s after it reappears (Pixhawk reboot = USB re-enumeration). MAVROS `gcs_url`
`udp://127.0.0.1:14561@` is the tools endpoint; the probe uses it when the relay/MAVROS hold
the port and refuses any other holder (two readers split the bytes). Alternatives argued in
`docs/sensors/pixhawk.md`: MAVROS on the tty (30 s retry, E-030), mavlink-router (not packaged
for 24.04, unverified reconnect), a watchdog restarting MAVROS (3-5 s, loses state). Costs:
USB has no isolation, Jetson reboot = USB reset, connector not for vibration; on the boat the
Pixhawk also gets a 5 V BEC/power module so it does not die with the Jetson's USB (T-201).
Ethernet stays the target; switching back is `link.type: eth`.

### C-021 · One OmniX table, thrusters named by corner; holds start without the UM982
2026-12-24 (feature-integration chat, from PLAN.md conflicts 2, 3, 7). `asv_control/core/omnix.py`
is the only table of corner -> ArduPilot motor number (front right 1, rear right 2, rear left 3,
front left 4; SERVOn_FUNCTION 33-36) and the only conversion from our signs (sway left +, yaw
CCW +) to ArduPilot's (lateral right +, steering clockwise +). The hull model mixes through it;
the gate (T-203), the Pixhawk simulator (conflict 1, not yet changed: `pixhawk_tools/sim.py`
`mix()`) and the setup panel use it next. Registry: `localization` no longer requires `gnss`
(the source selector handles a missing UM982, PLAN.md feature 1). Tests: one per axis.
Amended 2026-12-25 (T-414): the table now lives in `asv_common.vehicle`, next to the vehicle
mapping that uses it; `omnix.py` re-exports it (still one table).

### C-022 · The console may ask the boat to hold (changes C-017 rule 3)
2026-12-24 (feature-integration chat). Apon: "Just keep these features as a button on the console,
and when writing mission codes, I'll mention which missions are gonna use these features ... I'll
lock position from console and then push the boat by my hand". C-017 said the console never
drives. Now it never *steers* (no thrust, setpoint or joystick operation), but it may hold the
boat where it is the way a mission task does: lease station_keep as holder `console`, one
`/guidance/hold` goal with use_current; Release cancels it; pressing Hold again re-anchors under
the same lease; auto-hold yields and resumes by its own rules. Argued in the console README
against setpoints from the page (driving by laptop, handbook 5.3; no margin logic) and against
asking auto-hold to hold (two meanings for one rule). Rules: control lease; refused in
competition mode (not only during runs: a console hold is autonomy that the run lock would then
forbid the operator to stop from the console), while a mission runs and while another task holds
a motion feature; a mission start and switching competition mode on are refused while it holds;
`hold_max_s` (900 s) limit, link loss does not stop it; `hold_stop` is abort class; audited; the
push pad only on profile sim. Which missions use the hold features: Apon, when missions are
written. Answers Q-028.

### C-023 · The console may spin one thruster with ArduPilot's Motor Test (changes C-017, C-022 rule 3 and conventions section 8)
2026-12-25 (feature-integration chat). Apon asked for the panel to "spin one thruster at a time
at low throttle, to check it matches the diagram"; PLAN.md feature 3 had left Motor Test out of
the panel as his decision ("Motor Test arms the vehicle and switches off the radio and GCS
failsafes while it runs"). Alternatives (console README): RC overrides from the console (a second
writer of `/mavros/rc/override`; moves sticks, not one thruster), `MAV_CMD_DO_SET_SERVO` (refused
on outputs with a function, no timeout), Mission Planner's Motor Test page (a second tool on the
link, no record of the answer). Rules (`core/vehicle.py`): control lease; practice mode; Pixhawk
disarmed (ArduPilot starts a motor test on an armed, driven boat); no mission, gate, console hold
or task holding a motion feature; the operator's *thrusters clear* tick (10 min); the outputs'
functions read just before; 5-20 % (`spin_max_pct`), 0.5-5 s (`spin_max_s`) timed by the Pixhawk;
one at a time on the console's own clock plus 0.8 s (an overlapping test runs both motors [SITL]);
stop = the same command with timeout 0 (a disarm does not stop a test [SITL]), abort class;
audited. Mission start, console hold and competition mode on are refused while a spin or Apply
runs. The console still never steers.

## 9. Execution log

Newest first.

### 2026-12-25 (02:05-02:40) · T-414: `main` (T-203 gate) merged into the panel branch; gate on the vehicle mapping; E-040 rail (Claude, feature-integration chat)
- Apon on the Jetson (02:02): no Vehicle view, the rail "is not going down". Cause 1: while this chat
  built T-414 the planning chat built T-203 from the same base (`70c8d04`), merged it into `main`
  (01:56) and Apon's Jetson runs `main`; the panel is only on `feat/F-01-hold-heading-lock`. Cause 2:
  E-040.
- Merged `origin/main` into `feat/F-01-hold-heading-lock` (merge commit; `main` not touched). Both chats
  had created `asv_bringup/config/boat/vehicle.yaml` with different layouts (add/add conflict): one file,
  the mapping's layout (D-028), with the planning chat's MEASURED RC calibration (12 December, throttle
  trim 1500) as `rc_calibration` of the design default. Shared files touched (as section 5 asks):
  `asv_control` (gate: `Vehicle.from_mapping`, `Axis.reversed`, `ActuatorGate.set_vehicle`; node loads
  `asv_common.vehicle.load_active()` and re-reads it while idle, events `gate.vehicle`; `gate nudge` takes
  the outputs from it; `control.yaml` comment), `pixhawk_tools` (`control_switch` checks
  `PILOT_STEER_TYPE` instead of writing it; their mixer test now on the simulator's output model, mine
  replaced their `mix()`), `ardupilot_link.yaml` (`PILOT_STEER_TYPE` from settings to a FAIL hazard: one
  writer, the mapping, as Apon asked: "the only place this mapping is set ... redirect any other code").
  The panel's gate guard counts ENGAGING too. This chat's E-035 (PILOT_STEER_TYPE) was the planning chat's
  E-036: entry dropped, its SITL numbers added to E-036, references renumbered.
- E-040 fixed: rail compacts in two steps below 760 and 560 px of window height, scrolls with edge
  shades below ~450 px, built once (only the highlight moves, the chosen view kept in view; the bottom
  bar on phones too).
- Verified (sandbox): colcon test of the 8 packages the merge touched, 584 tests, 0 failures after
  updating 3 tests (two assumed the probe writes `PILOT_STEER_TYPE`, one the simulator's old factory
  `FRAME_TYPE 0`; the planning chat's mixer test now runs on the simulator's output model); gate 38 (3
  new: the boat file is the mapping, reversed sticks match the panel's `stick_pwm`, a new mapping only
  while idle); `sim_e2e.py` 40 checks PASS (a first run failed 2 console checks only because this chat's rail-test
  simulator held the test's port 8197); rail at 8 window sizes (1920x960 to 360x640): every view
  reached by wheel or swipe, click (150 ms press) and key, the chosen one stays in view; ruff, check_repo.
  Not rerun: `sitl_gate.py` (needs MAVROS, not in this sandbox): the gate's numbers for the design
  default are unchanged (test), and `Axis.pwm` is unchanged unless a stick is reversed.
- IDs: at 02:35 the viewer chat reserved D-027 and E-039 on `main` (T-102 stubs) while this chat had used
  them only on its branch (no stub on `main`: this chat's mistake against conventions section 11).
  Renumbered here: D-027 -> **D-028** (vehicle mapping), E-039 -> **E-040** (rail); D-028, C-023, E-040,
  Q-029 and T-414 reserved on `main` with stubs. Commits d7aca50 and a85eb71 still say D-027/E-039.
- Left: Apon checks out this branch on the Jetson (both features); the gate's check that the Pixhawk
  matches the mapping before it engages (nodes cannot read parameters, C-018: through
  `pixhawk_tools.autopilot` or param_guard T-202); merging into `main` (Apon).

### 2026-12-25 (early morning) · T-414: console Vehicle view, the motor and controller configuration panel (Claude, feature-integration chat)
- Apon (00:20): "I want a motor configuration panel, where I can modify it anytime, like, change
  the direction, change the numbering all from the web console ... there are times when the esc
  pins are plugged in wrong order"; it must show each of the 4 thrusters' number, output channel
  and direction next to an OmniX diagram, spin one at a time at low throttle, remap and reverse
  the transmitter's channels (throttle, yaw, lateral, mode, takeover) with live sticks, save /
  load / reset and write to the autopilot's parameters, and be "the only place this mapping is
  set. Remove or redirect any other code that sets it." Transmitter: FlySky FS-i6, i-BUS
  receiver on RC IN. Apon deferred the FlySky failsafe.
- Built: `asv_common/vehicle.py` (model, D-028) + `asv_bringup/config/boat/vehicle.yaml`;
  `pixhawk_tools/autopilot.py` (the panel's MAVLink link, component 195); pixhawk_sim: outputs
  from the model, motor test, `--vehicle`, `--rc-file`, `--safety`, every parameter the panel
  reads; console `core/vehicle.py` (runner, guards, C-023), `core/sim_vehicle.py` (laptop
  simulator's Pixhawk on a hull miswired on purpose), ops and a `vehicle` frame in `core/app.py`,
  backends' `vehicle_port`, `web/views/vehicle.js` (view 11, key `-`), styles; omnix.py imports
  the table from asv_common (C-021 amended).
- Redirected: pixhawk_monitor reads the takeover channel from the mapping (parameter
  `override_switch_channel` removed from pixhawk.yaml; re-read when the file changes);
  pixhawk_probe adds a read-only *vehicle mapping* check; mavros.launch.py sim passes `--vehicle`;
  ardupilot_link.yaml no longer claims frame and RC. No other code hard-codes a channel or output
  (grep of src, tools, scripts).
- ArduPilot, Rover-4.7.3 source and SITL (built in the sandbox, 7 min): motor test replaces the
  motor outputs in `set_servos` whatever the mode; percent mode honours `SERVOn_REVERSED`; stop =
  timeout 0; disarm does not stop it; overlapping tests run both motors; tests start on an armed
  vehicle; motor function moves apply within 1 s when disarmed, RCMAP needs a reboot;
  `RCn_REVERSED` applies to overrides; switch reversal needs `RC_OPTIONS` bit 7; `MODE_CH 0` = no
  mode switch; OmniX counts as skid steering in MANUAL (throttle and steering scaled together);
  `PILOT_STEER_TYPE 0` reverses the turn astern (the planning chat found it too: E-036). `predict_outputs` equals SITL within 1 us
  in 12 cases (now unit-test fixtures).
- Verified: unit tests above; colcon test of the changed packages 0 failures; the ROS console node
  against pixhawk_sim over MAVLink; Chrome clicks (laptop simulator): read, apply, 4 spins with
  answers from the simulated hull, fix, apply, 4 spins all ✓, phone and night layouts, no page
  errors; `sitl_vehicle.py` 20/20; `sim_e2e.py` 38 checks, 0 failures (the console now builds the
  Vehicle panel at start); lint and check_repo clean.
- Left: the boat steps (section 13); the gate (T-203) must take channels, reversal and
  calibration from the mapping and check the Pixhawk before it engages; Q-029 (ESC range, mode
  channel); the FlySky failsafe (Apon, later).

### 2026-12-24 (night) · T-203: actuator gate and strict control switch (Claude, planning chat)
- **Built:** `asv_control/core/gate.py` + `/control/actuator_gate` + `ros2 run asv_control gate`; `GateStatus`;
  `config/boat/vehicle.yaml` (RC channels, outputs); `control_switch.lua` + installer `control_switch`;
  `gate.launch.py`; feature manager ends every motion lease when the gate lets go.
- **Found:** (1) ArduPilot returns the sticks 0.5 s after the Jetson goes quiet: with the switch on the Jetson
  side the stick drove the boat (bench). (2) `RC3_TRIM 1064`: the Jetson's stop drove forward at 46 %.
  (3) `PILOT_STEER_TYPE 0` turns the steering round in reverse. (4) A task never noticed a lost lease: the renew
  reply was in the callback group of the timer waiting for it (`asv_system/ros/feature_client.py`), so it kept
  going after a takeover; fixed, with a test that fails without the fix. (5) The manager declared a boot
  feature failed if its process was half a second late and retried after 22 s; it now waits. (6) A MAVROS that
  crashed and restarted was sometimes handed old overrides and the thrusters ran again for 0.5 s; closed in the
  gate and in the script. E-035 to E-038.
- **Small fixes:** the probe FAILs on a vehicle that is not Rover; `pixhawk_sim` uses the firmware's OmniX table;
  the console protects the safety nodes under their registry names.
- **Verified:** unit tests (gate 35, manager and ROS integration 29, pixhawk_tools 46, console 76, guidance 41, sim 18);
  `sitl_gate.py` all PASS (Fast DDS and Cyclone DDS); `sim_e2e.py` 40 checks PASS on top of T-413, two of them new
  (a takeover ends a running hold). The console reads the gate (`/control/gate/status`): thruster tile, run lock.
- **Bench (Apon, 2026-12-25):** engage, `nudge --surge` (+56 us on all four outputs) and a takeover during a
  nudge work on the real Jetson and Pixhawk.
- **Merged into `main`** 2026-12-25 at Apon's request, together with the hold branch it is built on.
- **Left:** thruster corners (T-208); FlySky failsafe presets (T-207); a check that the
  Pixhawk's RC calibration still matches `vehicle.yaml` (setup panel, PLAN.md feature 3).

### 2026-12-24 (night) · T-413: console Hold view; E-034 launch arguments leaking (Claude, feature-integration chat)
- Apon: the rover is flashed, check the chats for the status and whether T-203 is still
  unfinished; keep the hold features as console buttons, test by locking position from the
  console and pushing the boat by hand.
- Chats: T-203 not started (no code on any branch; the PLAN chat parks it until the outputs are
  checked corner by corner). Boat status as in section 5 (Rover 4.7.3, probe results, no RC
  receiver, practice mode on, `RC3_TRIM`); that chat's three fixes and `practice_mode.py` are not
  in the repo.
- Built (C-022): `asv_console/core/hold.py` (runner: start, re-anchor, release, time limit, a
  goal ending by itself releases the lease; request rules; readiness lines; who moves the boat),
  `ros/ros_backend.py` (RosHoldPort: FeatureClient lease of station_keep's required features from
  the registry, HoldPosition with feedback and result, SetBool to auto-hold, `/sim/push` only on
  profile sim; subscriptions odometry, guidance, controller status and command at 10 Hz,
  auto-hold, features, events), six converters, `core/sim_hold.py` (laptop simulator on the real
  cores, D in the README), app ops `hold_status`, `hold_start`, `hold_stop`, `auto_hold_set`,
  `sim_push`, SSE frame `hold` at 5 Hz, guards; `web/views/hold.js` (view 6; keys 1-9 and 0).
  `asv_sim.core.closed_loop.Loop` (`simulate` now runs on it, results unchanged).
  `GuidanceStatus`: hold point `target`, held axes, heading error, excursions, time outside;
  HoldPosition feedback `elapsed_s` now set (was always 0). boat_sim logs one `sim.push` per push,
  not one per repeat. E-034 fixed.
- Verified: console 75 tests (`test_hold.py` 14, 3 runs in a row); guidance 41 and sim 18 after the
  refactor; `sim_e2e.py` 38 checks pass (section 8: console over HTTP, guidance leased as
  `console#N`, auto-hold yields, a 150 N push leaves the 1 m margin and is back in ~5 s, mission
  start refused, release with the excursion in the result, auto-hold resumes); Chrome clicks at
  human speed against the laptop simulator and the ROS sim stack (no page errors; day, dusk,
  night; 420 px phone layout); CI lint and `check_repo.py` clean.
- Left: the boat prerequisites (section 13: switch bench tests, motor map, T-203, odometry),
  then the shadow hand-push test with `profile:=bench`; merging the branch (Apon).
- 23:30: boat status corrected from the "ASV ROS 2 feature plan" chat (it had moved on since
  22:36): the receiver works and the strict `control_switch.lua` is installed; sections 5 and 13
  and the console README table updated. T-203 still not started anywhere.

### 2026-12-24 (evening) · T-412: auto-hold and hold margin; E-033 controller speed bug (Claude, feature-integration chat)
- Apon: hold "autonomously (and also manually) selected whenever this feature can help,
  specifically during station-keeping ... stay within the margin and recover position if pushed a
  lot"; tell what to do, whether it is ready, and do what is needed.
- Verdict given first: holding and recovery worked in sim (150 N shove, 3.4 m, back in ~8 s), but
  nothing selected it by itself, there was no margin, and manual selection was the terminal only.
- Built: hold margin in the reference generator (events left_margin / recovered / overpowered /
  regaining / reanchored; action and status fields; `task hold --margin`), return speed limit
  0.8 m/s, return limit 10 m with brake-then-anchor (D-026); auto-hold policy (ROS-free) + boot
  feature `/guidance/auto_hold` + `AutoHoldStatus` + `~/enable` + `task auto-hold on|off|status`;
  registry row `auto_hold` (T-412); configs (sim on, boat off until T-203); launch arg
  `auto_hold:=`.
- Found: E-033 (transits 20-30 % fast; fixed, regression test under hull mismatch); re-anchoring
  rules failed twice before the current one (see D-026); orphaned sim stacks in the sandbox
  (pitfall 35) failed a run for no code reason.
- Verified (sandbox): control 15, guidance 41, sim 18 tests; asv_system 26; `sim_e2e.py` 24 checks, 2 runs in a row,
  PASS (auto-hold at start, shove out of the margin and back, yields to a task and resumes, off/on,
  then all earlier checks with auto-hold off); seed sweeps (margin events 8/8, speed exact under
  mismatch); heading-lock study rerun (tables updated, conclusions unchanged).
- Left: auto-hold on the boat needs T-203 (section 13); Q-028 (manual switch on the transmitter or
  console); planned obstacle-aware return from a re-anchor (planner + collision guard T-205).

### 2026-12-24 · F-01, F-41, T-403..T-407: position hold and heading lock sim-verified (Claude, feature-integration chat)
- Apon: resume the hold and heading-lock work; push the unpushed branch first, merge `main`, read
  `claude/PLAN.md` (sections 1.3, 3, feature 4), finish the tests, push again; nothing
  sim-verified before its tests pass; do not merge to `main`.
- The 2026-12-21 work was still in the sandbox: pushed as is (`1000427`,
  `feat/F-01-hold-heading-lock`), then merged `main` (`c762857`, T-105 USB link; no conflicts).
- From PLAN.md: holds of position and heading are independent per goal (`Reference.position_mode`
  HOLD / TRACK / FREE; `HoldPosition` `hold_position`, `hold_heading`, `heading_lock`; CLI
  `--position-only`, `--heading-only`); one OmniX table and sign conversion (C-021); `localization`
  without `gnss` (conflict 7); Python kept, with a measured step time (D-023).
- Registry statuses lowered to implemented first, raised to **sim-verified** only after: control
  15 tests, guidance 23, sim 12 (hold in waves, 40 N push, yaw push breaks and relocks, each hold
  alone, odometry jump, heading hand-over ramp, 20 m square with the exact lock sequence,
  re-planning), asv_system 26, `colcon test` 0 failures; `asv_bringup/test/sim_e2e.py` through the
  feature manager 3 runs in a row (hold 0.16-0.18 m with the lock at 13-14 s; 20 m square
  0.08-0.10 m with 4 locks; push 0.30-0.32 m; features idle before, released after); new CI step. Seed sweep:
  hold 0.11-0.15 m and 0.5-0.8 deg over 6 seeds, square 0.11-0.14 m. Heading-lock study rerun:
  tables unchanged. `ruff` and `check_repo.py` clean.
- Found and fixed while testing: corner tie-break stalled progress (E-031); position-only hold
  reported 0 m error, which hid a 0.36 m error and led to D-024 (E-032); hold lock missed in ROS
  1 in 3 (hysteresis, D-025); `task` CLI exited 0 on failure and `task hold --no-lock` did
  nothing (fixed).
- Left: Jetson timing check (D-023), firmware in the loop (SITL + our hull over JSON, needs the
  gate T-203), real localization and the source selector (PLAN.md feature 1), Pixhawk simulator
  mixer (conflict 1), allocator deadband compensation, gains after T-401; Q-027. Docs: READMEs of
  `asv_control`, `asv_guidance`, `asv_sim`, `tools/studies/heading_lock/README.md`.

### 2026-12-21 · T-105: Pixhawk link over USB via `pixhawk_relay` (C-020, E-030) (Claude, Pixhawk chat)
- Apon: "No, I wanna establish the mavlink connection by usb, so help me build that so that it
  can properly communicate" (after Ethernet stayed `Link detected: no`, Q-026).
- `ardupilot_link.yaml`: `link:` block (type usb, devices, relay/tools ports). `pixhawk_tools`:
  `relay.py` + `core/framing.py` (new entry point `pixhawk_relay`), `devices.py` (tty holders),
  probe `--transport auto` (direct / through MAVROS's endpoint / refuse) and `--link`, INFO
  details shown, `SERIAL0_PROTOCOL 2` in the baseline, RTT warn 20 -> 35 ms (our board: ~20 ms,
  one Rover loop, MEASURED); simulator `--pty`, `--unplug-at`, `--replug-after`;
  `python3-serial` exec_depend. `mavros.launch.py`: link from the YAML, relay process
  (respawn), tools endpoint. `setup_pixhawk_host.sh`: `--check-usb` (device, group,
  permissions, ModemManager, who holds it), `--check-eth`. Docs: `docs/sensors/pixhawk.md` USB
  section, bring-up U0-U6, troubleshooting, pitfalls 12-15, design decision; package README.
- Verified (sandbox, simulator pty): MAVROS direct on the tty 12 s unplug -> back only 23 s
  after the replug (E-030); with the relay -> CONFIGURING at the replug, STREAMING +5 s; probe
  auto through the endpoint PASS (handshake 31 ms); `--check-usb` names the relay as the one
  reader. `colcon test` pixhawk_tools **45 passed** (22 core, 15 sim probe, 5 relay, 3
  devices); ruff E9,F clean; check_repo 0 errors.
- Bench 2026-12-24 (Jetson, USB): `--check` all PASS (`/dev/asv/pixhawk -> /dev/ttyACM0`);
  probe 0 lost of 1747, RTT p50 3.9 / p95 4.9 ms (MEASURED; 12-10's ~20 ms was not the floor);
  `MAV_GCS_SYSID` 255 and `RC_OVERRIDE_TIME` 3 were back at defaults (cause unknown, asked
  Apon); `--apply-link-params` set both, handshake PASS (17 ms), but RESULT stayed FAIL on the
  values read before the write: probe now re-reads after a write that needs no reboot (test
  added, 45 tests). MAVROS launch over USB: relay `UP` at once, `/pixhawk/status` link 2
  STREAMING, 13907 packets 0 dropped, RTT 1.9 ms, every stream at plan (ATTITUDE 10.00 Hz);
  only problem the absent RC receiver (Q-014). Monitor now logs state changes at the same
  severity too (STREAMING after CONFIGURING were both WARN, so it was silent).
  U3 PASS (probe beside MAVROS through the tools endpoint: all params PASS, handshake 7 ms,
  RESULT WARN = bench items only). U4 PASS: cable pulled ~5 s with MAVROS running -> relay
  `reopens 2`, `dropped while down 108` (MAVROS->Pixhawk during the outage, correctly
  discarded), `/pixhawk/status` STREAMING, `reconnects 1`, no restart. The Pixhawk is
  USB-powered only, so that unplug was also a power cycle (U5 covered on the bench; repeat it
  once the Pixhawk has its own 5 V).
- Merged into `main` 2026-12-24 at Apon's request (`c680262`); merged tree: 26 packages build,
  `colcon test` 364 tests, 0 failures, 1 skipped; ruff and check_repo clean.
- Left: U6 (10 min, 0 loss) on the Jetson (section 13); Q-026 (Ethernet cable), Q-014 (RC
  receiver), failsafes back on and the override switch before water (pitfall 32, T-201).

### 2026-12-21 · T-007..T-012: repo sync, feature framework (D-022), docs (Claude, feature-integration chat)
- Apon: "fix the errors, read all the chats and make the repo sync with all the latest pushes
  and updates; write documentation properly; make the structure so a feature is activated only
  when the required task calls it".
- Read every chat since 2026-11-27 (console, OAK/viewer, UM982, Pixhawk x3, VN-200, handbook,
  mission planning, synthetic data). Found: (1) the console chat's E-023..E-026 fixes (61 tests)
  were never pushed: its sandbox is gone (E-029); (2) branch `feat/T-110-viewer-recording`
  unmerged, with E-025/E-026 meaning different errors than the console's; (3) chat findings not
  in this file (Pixhawk bench 2026-12-10, bench failsafe changes 2026-11-29, OAK stale analysis
  2026-12-11, UM982 antennas 2026-12-13, 2027 rules): added below and in sections 3, 10-13.
- Recovered: the console chat's 36 file edits replayed from its transcript onto `6b695f6`, in
  order, each edit asserting its anchor (all applied); console pytest **61 passed** (same as the
  source chat), JS syntax checks pass. Commit `30d763d`.
- Merged the viewer branch (`0be750a`, D-021, E-025, E-026: those keep their numbers, pushed
  first); the console's unpushed E-025/E-026 became **E-027/E-028**, pitfalls 28-30 console,
  31 viewer; E-027 notes the console needs the full ffmpeg of E-026 on the Jetson too.
- Feature framework (D-022, T-009): new package `asv_system` (registry, `FeatureManagerCore`,
  `feature_manager` node, `RosLifecycleDriver`, `FeatureNode`, `FeatureClient` with
  `use`/`use_skill`, `EventLog`, `features` CLI, `demo_feature`); registry
  `asv_bringup/config/features.yaml` (43 features: drivers as boot plain nodes with their real
  node names, everything else planned with intended names; 8 skills); interfaces (T-008)
  `FeatureState(Array)`, `Health`, `SystemHealth`, `Event`, `Reference`, `ControlStatus`,
  `TrackedObject(Array)`, `AcquireFeatures`/`RenewLease`/`ReleaseFeatures`; launch
  `system.launch.py`, `boat.launch.py`, `sim.launch.py`.
- Found while testing: the client renewed at the default ttl/3 while the manager used the
  registry's ttl, so a lease could expire under a live holder (1 of 3 runs): the acquire
  response now carries the lease's ttl. `features skill` said "can run" for a skill whose
  dependencies were planned: fixed (closure checked). CLI aborted at exit ("terminate called
  without an active exception"): executor shut down first. `sim.launch.py` showed drivers FAILED
  for a second at start (manager up before them) and unlaunched demo features as FAILED: plain
  nodes are now awaited up to their activation timeout, and an on-demand feature whose node is
  not launched is STOPPED ("not running"), a problem only when a task asks for it. Now
  `sim.launch.py`: imu, attitude, camera, gnss ACTIVE; only `autopilot_link` reported (not launched).
- Verified (sandbox, RoboStack Jazzy): all 26 packages build, `colcon test` 351 tests 0 failures
  (before the last two fixes); asv_system 22 core tests + 4 ROS
  integration tests (real lifecycle nodes in one process: idle features silent, dependency
  order, renew across 2 ttl, crashed-holder expiry, refusal reasons, plain node vanishing),
  **5 runs in a row pass**; `system.launch.py profile:=sim demo:=true` + `features status` /
  `hold` / `skill` from a terminal: demo features IDLE -> ACTIVE under the hold -> IDLE 3 s after
  it ends; drivers not started show FAILED "... not running". `check_repo.py` clean.
- Also: CI lint step (ruff pyflakes-level everywhere, style in asv_system; 10 unused imports /
  f-strings fixed in asv_console, um982 sim test); `check_repo.py` validates the registry and
  warns when a fetched branch defines an ID differently; conventions sections 11-12 (ID
  reservation by push, push-or-hand-over, features), CLAUDE.md, `docs/README.md` (index),
  `docs/strategy/README.md` (map of the Project planning docs), `docs/architecture/FEATURES.md`,
  `tools/studies/holdfast/` (holdfast_sim.py reproduces the brainstorm's numbers).
- Not done: the synthetic-data kit (in that chat's zips, Q-025) and the teleop web page (Q-024)
  are not in the repo; C++ FeatureNode base (with the first C++ feature).
- Shared files touched: `asv_interfaces` (new msgs/srvs), `asv_bringup` (launch, features.yaml,
  package.xml), `asv_console` (recovered work, lint), `um982_driver/test/sim_integration.py`
  (lint), `.github/workflows/ci.yaml`, `tools/check_repo.py`, `CLAUDE.md`, `docs/`.

### 2026-12-11 · T-110: recording fails on the Jetson's ffmpeg (E-026); camera stale/latency/PoE analysis (Claude, viewer chat)
- Apon (21:18): the viewer's video does not record (errors after Record); the camera goes stale
  often, extra power did not help; latency large; USB or Ethernet? Asked for a deep analysis.
- Found: JetPack 7.2 pins NVIDIA's ffmpeg `7:8.0.1-nvidia1` (priority 600) over Ubuntu's; it is
  built `--disable-gpl --disable-swscale --disable-everything` (NVIDIA forum): no libx264, no
  pixel conversion -> every software encode fails. E-026.
- Fixed: `asv_viewer/core/video.py` `check_ffmpeg()` runs the recorder's exact commands on 4
  frames at node start and names what is missing on the page; Record refuses with that text.
  New `scripts/setup_ffmpeg_host.sh` (check; `--fix` installs NVIDIA's full `-nvidia` build or
  Ubuntu's, whichever passes the same test, and holds it; `--undo`).
- Verified (sandbox): 55 viewer tests (fake reduced build: libx264 and swscale messages, 409 from
  `/video/start`, page field); script against stub apt + fake reduced ffmpeg: check FAIL with
  the build flags, `--fix` picks `7:8.0.1-nvidia`, re-tests, holds; no passing candidate -> exit 1.
- Not verified: apt on the Jetson (which versions its repo offers); Apon's error text, dmesg,
  power setup and latency numbers asked for (stale analysis waits on them).
- Shared files touched: `scripts/` (new script), `README.md`, `docs/sensors/oak_d_lr.md` (row).

### 2026-12-11 · T-110: viewer records the colour feed to MP4; raw-frame transport fixed (Claude, viewer chat)
- Apon asked (11:35) for a timed recording in the 8080 viewer -> ROS bag recording (commit
  `3d47a93`); then (15:41) "I just want the feed that I'm seeing to be recorded as mp4 ... I play
  the camera using rgb:=raw ... the exact mp4 saved", for labelling.
- New `asv_viewer/core/video.py` (`VideoRecorder`, ROS-free): every received colour frame,
  unscaled, in order, piped to ffmpeg (libx264 ultrafast CRF 18, exact BGR->YUV); fragmented
  MP4 while recording, rewritten with the index first and timestamps rescaled to the measured
  rate at the end; `<name>_frames.csv` (frame, ROS stamp); non-blocking queue of 8 frames,
  drops counted; free disk checked; first-frame timeout. Page: Record panel's first choice
  "MP4 video", progress, download MP4 / frames CSV. HTTP `/video`, `/video/start|stop`,
  `/files/<name>`. Argued in the viewer README (vs bag->MP4 export, vs the console recorder).
- Found and fixed: (1) the node declared `min_free_gb` twice -> crashed at start (unit tests
  could not see it; the end-to-end run did). (2) Bag preset "Camera" lacked `/oak/rgb/image_raw`
  (no picture in raw mode; bug in `3d47a93`). (3) ffmpeg's default colour conversion made every
  level ~3-5 darker (grey 100 -> 96.3): `-sws_flags accurate_rnd+full_chroma_int` (exact,
  +18% encode time), parameter `video_exact_colour`. (4) E-025: raw frames lost in DDS ->
  D-021, `scripts/setup_dds_host.sh`, `asv_bringup/config/cyclonedds.xml`, viewer warning
  (`core/transport.py`). (5) From the console chat's raw-mode finding (11:55): subscribing to
  `/oak/rgb/image_raw/ffmpeg` (or any image_transport sub-topic) starts an encoder inside the
  camera driver on the CPU. Bag presets now follow the viewer's camera mode (raw: record
  `image_raw`, never `/ffmpeg`; H.265: the camera's own `/ffmpeg`), and "Every topic" excludes
  every plugin sub-topic (checked with real `ros2 bag record --all` in both modes).
- IDs: error numbers 023 and 024 and pitfall 28 are taken by the console chat's 11:55 entries
  (in the Project doc, not pushed yet), so this entry uses E-025 and pitfall 29. (P-01 merge,
  2026-12-21: the console chat's unpushed E-025/E-026 became E-027/E-028; this pitfall is 31.)
- Verified (sandbox, RoboStack): 53 viewer tests (colcon, 0 failures), pyflakes clean. Real
  viewer node, normal user `apon` set up by the script (run twice: idempotent; flags an old
  Fast DDS line), 1920x1200 bgr8 published at 30 Hz: viewer receives 30.08 Hz; 10 s MP4 = 301
  frames, 0 dropped, 30.0 fps, h264 yuv420p; frames extracted with ffmpeg are 301 consecutive
  published frames (identified by content), flat grey exact (88 -> 88.0); warning shown/absent
  correctly for Fast DDS, Cyclone without config, Cyclone set up (Playwright screenshot, no
  console errors).
- Not verified: the Jetson (encode rate on the Orin Nano CPU, the setup script there, the real
  camera in raw mode). Section 13.
- Shared files touched: `asv_bringup` (new `config/cyclonedds.xml`, README line), `scripts/`
  (new `setup_dds_host.sh`; `install_ros2_jazzy.sh` prints the next step), `README.md` (build
  step), `docs/sensors/oak_d_lr.md` (troubleshooting row). Why: the transport fix is host-wide,
  not the viewer's.

### 2026-12-11 · T-112: camera picture in every mode; recording rebuilt and verified (Claude, console chat)
- Apon (Jetson, 21:15): without `rgb:=raw` the console is black; recording "still sucks"
  (errors like no keyframe); wants a plain .mp4 of the live feed. E-027, E-028.
- Picture: new `core/stream_decode.py` (`StreamDecoder`): the camera's H.265 packets piped to an
  `ffmpeg` process, scaled to 1280 px / 15 fps, started at a keyframe with headers, drop to the
  next keyframe when behind (pipe shrunk to 4 KB so a backlog is visible), restart at the next
  keyframe if ffmpeg dies. Third colour source after decoded/raw topics, never in raw mode
  (E-024); only while a page shows the camera. Measured: first frame 0.2 s after a keyframe
  (`-analyzeduration 0` = 5 s default in ffmpeg: 1.7 s); ~60 % of one x86 core at 1920x1200x30.
- Recording: packets go live into `ffmpeg -c copy -use_wallclock_as_timestamps 1` (fragmented
  MP4, real arrival times) with a backup `.h265` used only if that ffmpeg fails; resync at the
  next keyframe after any gap (> 0.25 s of stream time or 0.5 s of silence), gaps listed in the
  `.json`; packet and image subscriptions in their own mutually exclusive callback groups (the
  shared reentrant group let two packets reach the file swapped); picture and video share one
  packet subscription. Page: length + label + one button (no "how", size or rate choices);
  fallback messages are information.
- Verified (sandbox, RoboStack, real console node, a stand-in camera publishing a real 1920x1200
  H.265 stream at 30 Hz like depthai_bridge: plain publisher, flags on I-frames, no raw images,
  no decoder node): picture 1.4 s after start; 10 s video 300-302 frames, 9.96-10.07 s, hevc
  1920x1200, 26 MB, no decoder errors (3 runs); camera killed 4 s into a 12 s video and back at
  ~7 s: 12.06-12.09 s, no decoder errors, gap noted (3/3 runs, after the ordering fix; 2 failed
  before it); 60 s: 1802 frames, 60.04 s, 156 MB, no errors; switch to raw mode and back without
  restarting the console: picture follows, raw video h264 5.07 s; first frame 0.69 s after the
  click with the camera view open, 0.94 s without; browser with human-speed clicks against the
  real node: REC sign, Stop, list, Play 200 video/mp4. 61 console tests (incl. 4 decoder tests,
  dropout and writer-death tests). `check_repo.py` clean.
- Apon's 22:51 screenshots (black view, "no camera picture to record") were the pushed version
  (`6b695f6`), before these fixes. Added: if nothing publishes on `topics.colour_encoded`, any
  FFMPEGPacket topic under `/oak/rgb/` is used (verified with the packets on the driver's own
  `/oak/rgb/image_raw/compressed` name and on `/ffmpeg`: picture + clean 5 s hevc video both).
- Not verified: the real camera (headers on every keyframe, CPU on the Jetson's cores).
- Shared files touched: `asv_bringup/launch/console.launch.py` (comment only; console's file).

### 2026-12-11 · T-112: console buttons lost clicks (E-023); recording signs (Claude, console chat)
- Apon (Jetson): "the recording button is not working, it just stays there"; asked for a sign
  that it is recording. Reproduced in a browser with a human-speed click (press, 150 ms,
  release): 3 of 4 clicks lost. E-023.
- Fix: `ui.held(panel)` (pointer held inside, or a field/dropdown focused) skips a rebuild; used
  by the header control button (now rebuilt only when control changes hands), banners, Missions
  run panel (Abort, Release), Record view (bag panel), System view (mode, processes), Camera
  panels. The video widgets are built once and updated in place.
- Recording signs: red **● REC m:ss / m:ss** badge in the header on every view (click -> Record
  view; just ● REC on a phone), red frame + badge on the camera picture (Camera, Conn), ● REC in
  the tab title, countdown + *Stop video* in the Camera toolbar, progress bar in Record view.
- Verified (sandbox, Playwright, human-speed clicks): Take control, Camera *Record video*,
  *Stop video*, Record view *Record video*, bag *Start recording* each work on the first click;
  toolbar controls are the same DOM nodes after 1 s; signs in Day, Night, phone width; no page
  errors; videos from those clicks 10.07 s for 10 s, shorter when stopped. 54 console tests pass.
- Merged into main before this: the T-105 branch (`6b695f6`), as Apon's Jetson was on it.
- Then Apon (Jetson, 11:34): *Camera H.265 only* -> "no camera keyframe within 3 s" while the
  camera streamed. E-024: in raw mode the driver's image_transport advertises
  `/oak/rgb/image_raw/ffmpeg` (an on-demand CPU encoder inside the camera driver), which the
  recorder took for the camera's H.265. Fix: no subscription while `/oak/rgb/image_raw`
  carries raw images (auto re-encodes at once, camera-only says "camera is in raw mode");
  keyframes also found from the slices (IRAP/IDR), not only the driver's flag; the wait error
  says "no packets" or "N packets, no keyframe". Verified through the real node: raw mode +
  an idle ffmpeg publisher -> refused / re-encoded (h264, 3.07 s); H.265 packets -> camera path
  (hevc, 3.03 s). 55 console tests.

### 2026-12-11 · T-112: camera video recording for a chosen length (Claude, console chat)
- Apon asked: "record the video feed of the camera for the selected time".
- New `asv_console/core/video.py` (`VideoRecorder`, ROS-free): in the H.265 boat mode the
  camera's own packets (`/oak/rgb/image_raw/ffmpeg`, FFMPEGPacket; driver sets flags=1 on
  I-frames) are written to `.h265` from the first keyframe whose VPS/SPS/PPS it finds, then
  `ffmpeg -c copy` -> `.mp4` (no re-encoding: full 1920x1200x30, ~150 MB/min at 20 Mbit/s,
  what the detector sees). Raw mode, or keyframes without headers, or no keyframe in 3 s ->
  the newest colour frame at a fixed rate piped to `ffmpeg` (libx264 veryfast, 2 threads,
  fragmented MP4), 1280 px / 15 fps default. Free disk checked before and every 2 s, max
  30 min, `<name>.json` beside each video (who, when, how, `rgb.*` camera settings). Argued
  in the console README (rosbag: not a video; decode + re-encode: several cores on an Orin
  Nano, which has no hardware encoder, and quality lost twice).
- Page: Camera view toolbar (length + *Record video*, countdown, *Stop video*); Record view
  panel (lengths 10 s - 30 min or minutes/seconds, label, how, re-encode size/rate, progress,
  list with Play / Download / Delete); Recording tile shows `VID m:ss`. HTTP `/api/video`
  streams files in chunks with Range requests. Ops `video_start/stop/delete` need control
  (refused by the run lock like every operation), `video_list` read-only.
- `package.xml`: `ffmpeg` (rosdep key checked in rosdistro base.yaml) and
  `ffmpeg_image_transport_msgs` (already resolved for oak_tools).
- Verified (sandbox): 54 console tests (colcon, 0 failures), incl. `test_video.py` with a real
  libx265 stream cut into per-frame packets: joined mid-GOP -> starts at a keyframe, 2 s ->
  50-66 frames, hevc 320x200, `.h265` removed after conversion; headers only at stream start
  -> re-encoded with the reason; raw -> h264; refusals, cancel, no picture, path traversal;
  HTTP flow against the simulator. Real console node: H.265 packets published as FFMPEGPacket
  (like depthai_bridge) -> camera path, 3 s video = 90 frames, 3.000 s, hevc; publisher gone
  -> re-encoded from `/oak/rgb/image_raw` (fake_oak), 46 frames, 3.07 s, h264, with the
  reason. Browser (Playwright, simulator): Camera view countdown, Record view progress and
  list, no console errors. `check_repo.py` clean.
- Not verified: the real camera's keyframes carry VPS/SPS/PPS (if not, the console says so and
  re-encodes; README bring-up step 8), re-encode CPU on the Jetson.
- Shared files touched: none outside `asv_console` (+ this file).

### 2026-11-30 · T-112: camera view in raw mode, driver services, camera panels (Claude, console chat)
- Apon (Jetson, 17:07): camera visible in the bench viewer (8080), not in the console; sent
  `ros2 param list /oak` and `ros2 service list` (Q-019). E-022.
- Colour source: new `core/image_source.py` (`SourcePicker`, ROS-free): ranked candidates
  `topics.colour` (`/oak/rgb/image_decoded`) then `colour_fallbacks` (`/oak/rgb/image_raw`);
  the first with an Image publisher that delivers frames; silent for 4 s -> next, retried only
  when its publisher restarts; NO CAMERA shows the reason. Alternatives argued in the console
  README (a parameter per camera mode; a camera-mode argument). Missing image converter now
  warns instead of failing silently.
- Q-019 resolved from Apon's output + depthai-ros source: services `stop_driver`/`start_driver`
  (console defaults were `stop_camera`/`start_camera`, which the driver does not have:
  `/oak/stop_camera` in the list was the console's own client); `r_set_auto_exposure_limit`;
  no brightness/contrast/saturation (removed from the panel, note says use exposure);
  `r_whitebalance`/`r_focus` declared only when their switch is on at camera start, and
  switching manual WB on later applies an uninitialised value (`get_parameter` into an unset
  int). The console now refuses a switch whose value the node lacks (`unbacked_switches`, from
  the panels' `enable` keys) and profiles skip it with the reason; the console's simulator no
  longer has `r_whitebalance` (like the camera).
- Verified (sandbox, RoboStack): 49 tests (colcon, 0 failures); real console node with
  `oak.launch.py sim:=true` (raw `/oak/rgb/image_raw`) + an idle publisher on
  `/oak/rgb/image_decoded`: NO CAMERA with "has a publisher but no frames ... raw mode?" for
  4 s, then the picture from `image_raw` (frame std 13 -> 70); camera restart through
  `stop_driver`/`start_driver` OK, picture back. `check_repo.py` clean.
- Shared files touched: none outside `asv_console` (+ this file).
- Left: Apon pulls + rebuilds, checks the camera view in his mode; manual white balance from
  the console needs `rgb.r_set_man_whitebalance: true` + `rgb.r_whitebalance` in `oak.yaml`
  (OAK chat's file, his choice).

### 2026-11-30 · T-105: Pixhawk link: pixhawk_tools, MAVROS config, SITL-verified (Claude, T-105 chat)
- Research: ArduPilot networking (NET_ params, 4.5+), Rover 4.7.x stable (4.7.2) and its
  parameter renames (MAV_SYSID, MAV_GCS_SYSID, MAVn_), ArduPilot source (Rover-4.7.2 tag):
  override acceptance (`sysid_is_gcs`), `RC_OVERRIDE_TIME` (0 disables, -1 never), the RC
  Override Enable switch (LOW disables and clears, MIDDLE no change), no-receiver behaviour,
  param-download stream penalty; board ids (CUAV V6X v1 = Pixhawk6X target, 53; V6X-v2 = 7001);
  MAVROS 2.16 allowlist semantics (allowlist only re-admits denylisted names).
- New `src/asv_drivers/pixhawk_tools`: ROS-free core (IDs, message plan + request policy,
  link baseline with 4.6/4.7 names + hazard checks, meters, override handshake, monitor
  decisions), `pixhawk_probe` (pymavlink: heartbeat, firmware/board, params vs baseline,
  hazards, rates, loss, TIMESYNC RTT, override handshake on an unused channel with measured
  timeout, `--apply-link-params --reboot`), `pixhawk_monitor` (`/pixhawk/status`, diagnostics,
  rate ownership, one request at a time), `pixhawk_sim` (USB + network ports appearing only after
  NET_ setup and reboots, 4.6/4.7 names, PARAM_ERROR, overrides as RC_Channel.cpp, faults),
  `test/sitl_compare.py`.
- Shared files touched (as section 5 asks): `asv_interfaces` (new `AutopilotStatus.msg`,
  CMake list, README), `asv_bringup` (new `launch/mavros.launch.py`, `config/boat/
  ardupilot_link.yaml`, `mavros.yaml`, `pixhawk.yaml`, `udev/99-asv-pixhawk.rules.in`;
  `sensors.launch.py` gains `pixhawk:=false` opt-in; package.xml exec_depend; README),
  `asv_console/config/processes.yaml` (mavros entry no longer planned, `mavros_sim`, device
  `pixhawk: /pixhawk_monitor`), CI (pymavlink pip step), `scripts/setup_pixhawk_host.sh`,
  `docs/sensors/pixhawk.md`, `src/asv_drivers/README.md`.
- Verified (sandbox): ArduPilot Rover 4.7.2 SITL built from source (`--model motorboat`):
  probe over USB-like TCP from factory -> `--apply-link-params --reboot` -> all params PASS;
  probe over both network ports: rates at plan, 0 loss, override accepted (first seen 30-70
  ms), override timeout measured 0.54-0.56 s for 0.5; `sitl_compare.py` 5/5 scenarios agree
  with the simulator (wrong GCS id, timeout 0, ignore-overrides bit, switch on the test
  channel). MAVROS (RoboStack 2.16, flat sandbox geoid) + monitor against SITL: allowlist
  verified (all other plugins "ignored", no setpoint topics), STREAMING in ~12 s with all 7
  measured messages at plan. Found E-020 (param download) and E-021 (monitor crash), both
  fixed. Simulator: FCU reboot mid-run -> rates re-requested, STREAMING again in ~9 s.
  pixhawk_tools 33 tests; repo `colcon test` 263 tests, 0 failures, 1 skipped;
  console 42 tests still pass; `check_repo.py` clean.
- Not verified: anything on the real Pixhawk (firmware, Ethernet cable, network profile on
  the Jetson, MAVROS from apt with the real geoid, a real receiver's timeout behaviour).
- Left: Apon answers Q-022, runs `docs/sensors/pixhawk.md` steps 0-7 (section 13).

### 2026-11-30 · T-112 fix: console process registry used wrong node names (Claude, console chat)
- Flagged by the other chat: `asv_console/config/processes.yaml` listed `/vn200` and `/um982`;
  the drivers run as `/vn200/vn200` and `/um982/um982` (namespace + name). E-019.
- Fixed the names (registry and the console's simulator, which shared the mistake). Found
  while checking: the start check looked only at processes the console started, so with the
  drivers running from a terminal, *Start VN-200* would have launched a second driver on the
  same serial port. Now a `devices` map (`vn200: /vn200/vn200`, `um982: /um982/um982`,
  `oak: /oak`) names each device's holder, and a start is refused while that node or one of the
  process's own nodes is in the ROS graph (README safety rule 5, design decision argued there).
- New tests: the registry's names checked against `asv_bringup/launch` by parsing the launch
  files (fails on the old names, checked); refusal of a device held outside the console.
  Fixed a timing-dependent mission-flow test (fixed sleep -> poll; failed once under colcon).
- Verified (sandbox, RoboStack): pytest 42 passed; `colcon test --packages-select asv_console`
  3 runs, 42 tests, 0 failures; real console node vs `sensors.launch.py sim:=true` started from a
  terminal: sensors/um982/oak show *up (external)*, starts of vn200/um982/sensors/oak refused
  with the node names, viewer starts. `tools/check_repo.py` clean.
- Shared files touched: none outside `asv_console` (+ this file).
- Left: nothing for this fix; Q-019 (depthai parameter and service names) still waits for the
  Jetson output.

### 2026-11-30 · T-112: operator console (Claude, console chat)
- Research: whole project (memory, mission plan, sensor docs, architecture, handbook 5.3), Team
  Inspiration's `rx26_asv` ground station (adopted: parameters from node descriptors, protected
  nodes, pictures subscribed only while a page asks, camera profiles, auto-record, stale shown as stale;
  not adopted: laptop-side app), depthai-ros v3 runtime parameters (exposure, ISO, WB,
  sharpness, denoise, AE limit/region; no runtime brightness; fps/resolution need a restart).
- New `src/asv_console` (C-017): ROS-free core (telemetry, verdicts, params/panels/profiles,
  missions/preflight, authority, SSE hub, HTTP server, recorder, processes, system info,
  render, simulator), ROS node (`ros/ros_backend.py`, `convert.py`, `console_node.py`), page
  (vanilla ES modules, Day/Dusk/Night palettes after ship chart displays, 9 views), config
  (`console.yaml`, `panels.yaml`, `profiles.yaml`, `processes.yaml`, `record_presets.yaml`).
- Shared files touched (said here as section 5 asks): `asv_interfaces` (new `TaskStatus.msg`,
  `MissionStatus.msg`, `action/RunMission.action`, CMake list, `action_msgs` depend, README),
  `asv_bringup` (new `launch/console.launch.py`, `config/missions/` with 7 missions + README,
  `config/course/sim_lake.yaml`), `asv_mission/README.md` (served interfaces),
  `docs/conventions.md` (layer list).
- Verified (sandbox, RoboStack Jazzy): `colcon build` + `colcon test --packages-select
  asv_console asv_interfaces`: 40 tests, 0 failures (core rules, the HTTP API against the
  simulator incl. the full mission flow with the competition run lock, converters). ROS node
  with `sensors.launch.py sim:=true`: GNSS, heading, IMU, camera tiles from the real driver
  messages; clock tile WARN at -7.9 ms (no PPS in the sandbox, as expected); VN-200 parameters
  listed read-only and a write refused by the node; `/oak_horizon_ae` parameter set; colour and
  blend frames, depth 1.52 m below the bow; mission start refused "no RunMission action server
  (T-701)"; `ros2 bag record` MCAP written and closed on SIGTERM (E-017). Screenshots of every
  view checked in Day, Dusk, Night and at phone width; no console errors.
- Left: Jetson bring-up (section 13); real camera panels against depthai's installed parameter
  names (Q-019); T-701 serves `RunMission`; tracker/gate/e-stop/localization publish their
  console keys (README "Telemetry keys").

### 2026-11-29 · T-103: PPS overlay verified clean on the Jetson (Apon + Claude)
- Apon, 23:40, after `d478f99` (remove, reboot, install, reboot): `--verify`: `/dev/pps1`
  `um982-pps.-1` (pps0 ktimer), PAC.06 used by um982-pps, 25W before and after, overlay
  carries odm-data, **live device tree differs from the boot loader's own only by the
  um982-pps node**, PCIe/USB/network devices same. Step 5 overlay part: PASS (MEASURED).
- Left (needs the JST SH cable, antennas, a fix): wire J1 pin 9 -> header pin 7, pin 11 ->
  pin 6; `sudo ppstest /dev/pps1`; `sudo ./scripts/setup_um982_time.sh` (finds um982-pps by
  name); `chronyc sources` PPS `*`. After any L4T update: rerun `--verify` (the FDT file is
  the packaged one; an update replaces it and the overlay must still apply).

### 2026-11-29 · T-103: PPS overlay on the Jetson; odm-data lost with FDT, fixed (Apon + Claude)
- Apon installed and rebooted (23:19). `--verify`: `/dev/pps1` named `um982-pps.-1` (pps0 =
  ktimer), PAC.06 used by um982-pps, power mode 25W before and after (MEASURED). Live-tree diff:
  the um982-pps node, `linux,uefi-mmap-*` (vary per boot), and **`/chosen/odm-data` gone**
  (`gbe-uphy-config-8`, `hsstp-lane-map-3`, `hsio-uphy-config-0`): the boot loader adds this
  node from its flash config to its own tree, not to an FDT from /boot. Effect unknown (UPHY
  lane settings: PCIe/USB 3/Ethernet); not acceptable to leave unexplained.
- Fixed in the script: `--install` copies the live odm-data node (path and properties read from
  /proc/device-tree) into the overlay, nested from "/" so it applies with or without /chosen
  (fdtoverlay-tested both); refuses to install from a boot that already has um982-pps
  (`--remove`, reboot first); snapshots `lspci`, `lsusb -t`, `ip -br link`; `--verify` diffs
  them too and ignores uefi-mmap.
- Apon's next `--verify` (23:23): um982-pps OK, 25W, but odm-data still absent; uefi-mmap and
  wlP1p1s0 shown as differences. Those two were `--verify` artifacts (the old snapshot kept the
  uefi-mmap lines; interface order changed between boots): fixed (filter applied to both,
  interfaces sorted) and `--verify` now says whether the installed overlay carries odm-data.
  Open: whether the reinstall ran with the new script, or the boot loader rebuilds /chosen.
  Background: ODMDATA selects the UPHY lanes at boot, before Linux (MB1/BCT), so the node
  in the kernel's tree may only be informational; PCIe list identical supports that.
- Reinstall still gave "overlay carries odm-data: no". Cause (mine): `/proc/device-tree` is a
  symlink to `/sys/firmware/devicetree/base`, and `find "$DT_DIR"` does not descend into a
  symlinked start point, so the script never saw odm-data; the sandbox test used a real
  directory. Fixed (`find "$DT_DIR/"`), retested through a symlink; the script now warns when
  no odm-data is found. Lesson: test against the same kind of path the device has (symlinks,
  sysfs), not a plain copy.

### 2026-11-29 · T-103: PPS dry run on the Jetson: wrong DTB caught before install (Apon + Claude)
- Apon's dry run (23:13): board compatible `nvidia,p3768-0000+p3767-0005-super`; the only
  `/boot/dtb/kernel_*.dtb` is `kernel_tegra234-p3768-0000+p3767-0005-nv.dtb` (no "super"); the
  script picked it for the FDT line. Nothing was installed.
- Why it matters: OVERLAYS is applied only together with an FDT line (NVIDIA forum reports),
  and FDT replaces the tree the boot loader uses today (from UEFI, no FDT line now). A non-super
  tree would likely boot the Super kit without its Super power modes (assumption; the two trees
  differ by the -super compatible).
- Fixed: the script reads the compatible of every DTB under /boot with `fdtget` and uses only
  one that matches the running board (or `FDT_FILE=`); otherwise it refuses. Tested both ways.
- Apon, 23:16: the Super tree is `/boot/tegra234-p3768-0000+p3767-0005-nv-super.dtb` (package
  `nvidia-l4t-kernel-dtbs`, next to `-0005.dtb` and `-0005-nv.dtb`); the fixed script picks it.
  Power mode now `25W` (MEASURED).
- Added `--verify`: `--install` saves the live tree (`dtc -I fs`, boot-varying values dropped)
  and `nvpmodel -q` to `/var/backups/um982-pps/`; after the reboot `--verify` prints the PPS
  devices, PAC.06, the power mode before/after and the live-tree diff (expected: only the
  `um982-pps` node). Catches anything the UEFI tree had that the packaged file lacks. Tested
  on a fake tree.

### 2026-11-29 · T-103: PPS pin and overlay script (Claude, T-103 chat)
- Apon's `jetson_pps_info2.txt`: `/dev/pps0` is **"ktimer"** (the kernel's PPS test source,
  pulses with no wire: chrony would have locked to it; the name lookup fixed earlier prevents
  it); `__symbols__/gpio` = `/bus@0/gpio@2200000`; dtc present; jetson-io has no pin text to
  grep (its table is in the device tree).
- Pin: header pin 7 = PAC.06 (NVIDIA Jetson.GPIO table for Orin NX/Nano, line 144 = this
  Jetson's gpioinfo line 144); DT spec `TEGRA234_MAIN_GPIO(AC, 6)` = 166 (kernel header).
  Alternatives argued in `docs/sensors/um982.md` (Time: PPS and chrony).
- New `scripts/setup_um982_pps.sh`: dry run by default; `--install` adds a boot entry
  `um982pps` (primary + FDT + OVERLAYS) as DEFAULT, primary untouched, backup kept; `--remove`.
  Tested in the sandbox on a copy of Apon's `extlinux.conf` with a fake device tree: dry run
  as non-root, install, reinstall (one entry), remove (byte-identical), refusals (other board,
  other carrier, no `__symbols__`, non-root install); the overlay applied with `fdtoverlay`
  to a base tree gives `um982-pps { compatible = "pps-gpio"; gpios = <&gpio 166 0>; }`.
- Not verified: that L4T R39.2.2's boot loader applies it (Jetson run), the FDT file name on
  the Jetson (`/boot/dtb/kernel_*.dtb`; the script refuses if not exactly one), pulses (needs
  the wire, the JST cable and a fix).

### 2026-11-29 · T-103: Jetson facts for PPS (Apon + Claude, T-103 chat)
- Apon's `jetson_pps_info.txt`: "Jetson Orin Nano Engineering Reference Developer Kit Super",
  L4T R39.2.2; extlinux has no OVERLAYS line; jetson-io installed; `pps_gpio` built into the
  kernel (no module to load); header-candidate lines (PAC.06, PN.01, PQ.05, PQ.06, PH.00, PG.06)
  all unused inputs. **A `/dev/pps0` already exists** (root-only, no wire attached; `nvpps`
  loaded, used by mttcan): not ours.
- Fixed: `setup_um982_time.sh` would have pointed chrony at that `/dev/pps0` as soon as it
  existed. It now finds the UM982 device by its pps-gpio name `um982-pps` (or `PPS_DEV=`), lists
  every PPS device, and writes no PPS line otherwise. Docs and D-019 updated (`/dev/ppsN`).
- Left: Apon runs the read-only checks (what `/dev/pps0` is, header pin table from jetson-io,
  `__symbols__` in the live device tree, dtc); then `setup_um982_pps.sh` (overlay) is written.
  Connector: J1 is JST SH (1.0 mm) per the ELT0213 datasheet; Apon wrote GH: to check.

### 2026-11-29 · T-103: bench step 2 PASS on the Jetson (Apon + Claude, T-103 chat)
- Apon, 22:43, after `e5ef989`: `--query` reads CONFIG, MODE, port COM1 and the log list
  (COM1 BESTNAVB 0.1 s, UNIHEADINGB 0.1 s, RECTIMEB 1 s). `--seconds 20`: `RESULT: PASS`;
  link 0 CRC errors (109 bytes discarded at connect: the previous run's stream cut by UNLOG),
  log list verified, owned settings already in place, time `UNKNOWN wk1` (status 201) ignored
  as intended, no fix (no antennas). Exit code not captured (paste cut).
- Rates read 9.6 Hz (191 epochs) where the previous run read 10.0: the probe divides by the
  first-to-last span, so it cannot tell dropped epochs from a gap at start. Added a count of
  missing epochs and the largest gap from the receiver's own epoch counter. Sim integration
  10/10 PASS.
- Rerun 22:52: 0 bytes discarded, **0 missing epochs, largest gap 100 ms**, still 9.6 Hz: 191
  epochs 100 ms apart by the receiver's counter (19.0 s) arrived over ~19.9 s of host time.
  So before a fix the receiver paces its epochs ~4-5 % slower than it labels them (free-running,
  no satellites). Not a driver fault; to check outdoors with a fix (step 3: expect 10.0 Hz).
- Left: PPS pin + overlay (Jetson GPIO info asked); steps 3-8 when the antennas arrive.

### 2026-11-29 · T-103: bench step 2 first run; E-016 fixed (Claude, T-103 chat)
- Apon, Jetson, after E-015: `--query` reads identity, the full factory CONFIG (17 items +
  COM1-3 at 115200), MODE ROVER UAV, port COM1; only UNILOGLIST unreadable. `--seconds 20`:
  link PASS (0 CRC errors), rates 10.0/10.0 Hz, owned settings already in place (factory
  values match), heading NONE (no antennas, expected). Two bugs (E-016): "400 of 400 at FINE
  time" with `time ?` and host minus GNSS +1.479e12 ms (week 1 before the first fix), and the
  log list not read in either run.
- Fixed: time trusted only for listed FINE values and week >= 2300 (driver, node, probe);
  probe shows the unlisted value (`?255 wk1`); `readLogList` waits up to 2 s for the list
  itself; `--raw` lines carry their arrival time. Simulator: week 1 before the fix,
  `--nofix-time-status`, `--loglist-delay-ms`; new integration scenario 10.
- Verified: 46 unit tests (plain CMake), colcon um982_driver build + tests 0 failures,
  sim integration 10/10 PASS as a non-root user.
- Raw capture (`--raw --send UNILOGLIST`, 22:36): list 33 ms after its OK, lines `<` TAB
  entry; status byte 201 at ASCII UNKNOWN; the 20 s run's logs still streaming (not saved,
  the driver UNLOGs at start). Fixed the framer (TAB), named 201; 48 unit tests, colcon 188
  tests 0 failures, sim integration 10/10 PASS non-root.
- Left: Apon reruns `--query` and `--seconds 20` (expect the log list verified).

### 2026-11-29 · T-103: bench step 1, real firmware reply format fixed (Claude, T-103 chat)
- Jetson: `--scan` found the UM982 on ttyUSB0 (FTDI FT230X, serial DK0MZ7J0), firmware
  R4.10Build25623, 115200 baud; `/dev/asv/um982` by serial; latency 1; `--query` read identity
  and port COM1 but no CONFIG/MODE/UNILOGLIST, and the probe failed "did not answer 'UNLOG'".
- Cause (E-015, from Apon's raw capture): this firmware's `$command`/`$CONFIG`/`#MODE` checksums
  include the sync character, and UNILOGLIST has no checksum at all. Fixed in the framer (both
  XOR variants; unchecked multi-line UNILOGLIST only), 3 tests built from the captured bytes,
  simulator now answers in that format with the unit's real factory CONFIG list. Probe: `--raw`
  prints the unvalidated reply. Also earlier: `--scan` no longer opens flight-controller ports.
- Verified: 45 unit tests PASS (plain CMake), sim integration 9/9 PASS as a non-root user.
- Left: Apon reruns `--query` and `--seconds 20` (step 2); PPS pin and overlay; steps 3-8 when
  the antennas arrive; UNILOGLIST entry layout with logs running (check on the bench).

### 2026-11-29 · T-103: UM982 driver, probe, simulator, interfaces; sim-verified (Claude, T-103 chat)
- Apon: board GNSS.STORE ELT0213r1 (UM982), USB-C to the Jetson, unused (factory settings),
  antennas being bought, nothing wired. Datasheet (J1): pin 5/6 COM2 RX/TX, 9 PPS, 10 EVENT,
  11 GND, 12 +5 V -> COM2 to the Pixhawk; USB-C = COM1 expected (driver detects it).
- Written: `um982_driver` (core, node, probe with `--scan/--query/--send/--apply-settings`,
  simulator, bag report, 42 unit tests incl. two real UM98x frames from pyunigps test data and
  the manual's CRC example), `GnssHeading` + `GnssStatus` (`asv_interfaces`, shared: new files
  only), `gnss_main`/`gnss_aux` (shared: `extrinsics.yaml`, `extrinsics_example.yaml`,
  `asv.urdf.xacro`, C-016), `um982.launch.py` + `config/boat/um982.yaml`, `sensors.launch.py`
  includes it (shared), `asv_bringup` exec_depend, udev template, `scripts/setup_um982_host.sh`,
  `scripts/setup_um982_time.sh`, CI step running the UM982 sim integration as non-root (shared:
  `.github/workflows/ci.yaml`), `docs/sensors/um982.md` (bring-up 0-8, troubleshooting, design
  decisions). vn200_driver untouched (its serial port class was copied, not shared).
- Verified in the sandbox: repo 182 tests, 0 failures; `sim_integration.py` 9/9 PASS as root
  and as a non-root user (clean link exact to float precision with stamps = epochs, flash
  written once then never, corrupted link, COM2 at 460800 detected and switched, 20 Hz refused
  in the receiver's words, wrong baseline -> never valid with the reason, host clock 1.5 s off
  -> stamps follow host, hidden CONFIG item not saved, indoors PASS); `um982.launch.py
  sim:=true` and `sensors.launch.py sim:=true`: fix/heading/velocity 10 Hz, status 5, time 1,
  heading valid, diagnostics OK; `record_vn200.sh t103_sim /um982/...` recorded 20 topics incl.
  `/um982/heading` (GnssHeading decoded); bag report runs on it. Setup script tested with
  stubbed udevadm (CH340 without serial -> USB-path rule; flags a CH340 rule left over).
- Found while reading ArduPilot: auto-config rewrites receiver-wide settings every 15 s -> C-015.
- Left: Apon runs the identification commands on the Jetson (firmware, USB bridge, COM port,
  udev leftovers, GPIO table); then steps 1-3; PPS pin + pps-gpio overlay; steps 4-7.

### 2026-11-29 · T-101: bench bring-up closed for now (Apon)
- Apon skips the re-recorded bench bag (indoors). Verified on the real unit over USB on the
  Jetson: udev/permissions, port detection, 921600 link (0 CRC errors in >33k packets), rates
  200/50/50/10/5 Hz through ROS, clock sync (jitter 0.5 ms), attitude vs accelerometer
  0.05-0.13 deg, pitch sign, magnetometer streaming and tilt-compensated heading within
  ~0.4 deg of the VN-200 heading at a clean spot, TF, diagnostics.
- Deferred, NOT verified: roll sign (one run opposite: side lowered unclear); INS/GNSS
  (needs sky view: fix, TRACKING, antenna); magnetometer calibration (unit applies none;
  bench spot magnetic); full turn; static drift (roll 13.0 -> 11.7 deg in 134 s,
  unexplained); `/vn200/status` in a bag with the fixed script; flash save on the next power
  cycle; `.bashrc` (old `~/ros2_ws`, Fast DDS vs Cyclone D-016).

### 2026-11-29 · T-101: step 4, ROS bring-up on the Jetson
- Launch clean: port 1 detected, 921600, link load 20 %, attitude_tf mount loaded. No flash
  write this start: register 67 already read 2,1,0,0 in RAM (written by the rejected E-013
  run, never saved). The first start after a power cycle will save it and reset (expected).
- Measured (MEASURED): `/vn200/imu` 199.99 Hz, period jitter (std) 0.42 ms, 4-7 ms min/max;
  `/vn200/mag` 49.98 Hz; status link 2, ins_mode 0 (indoors), gravity angle 0.13 deg, clock
  -9.4 ppm vs NTP host, jitter 0.51 ms, CRC 0, reconnects 0, temperature 36.9 C;
  `base_footprint -> base_link` published (roll 13.0 -> 11.7 deg, pitch 2.3 -> 2.7 deg over
  134 s while left alone: settling or filter? -> the new report answers it from a bag).
- Found and fixed:
  1. Bag lacked `/vn200/status`: the recording shell had only `/opt/ros/jazzy` and an old
     `~/ros2_ws` (old `vectornav`, `vectornav_msgs`, `sllidar_ros2`) sourced. `record_vn200.sh`
     now sources the repo install itself, refuses to start if `asv_interfaces` does not
     resolve, uses `--topics`, and prints `ros2 bag info` + the report after Ctrl-C.
  2. Diagnostics said ERROR "unit reports a sensor error" for the GNSS error flag alone,
     which the unit sets whenever it has no fix/PPS (indoors). Now WARN with a message that
     says so; IMU and magnetometer/pressure errors stay ERROR; GNSS error flag listed.
     Simulator now sets the flag without a fix, like the unit; verified through ROS.
  3. New `vn200_driver/tools/vn200_bag_report.py` (counts/rates, stamp gaps, roll/pitch drift
     of attitude vs accelerometer tilt, |B|, HSI applied?, INS modes, worst diagnostics).
     Tested on a simulator bag recorded by the script (15 topics incl. status) and on
     synthetic attitudes.
- Also seen: the CLI used Fast DDS (`RTPS_TRANSPORT_SHM` warning), not Cyclone (D-016): to
  check the Jetson's `.bashrc` (`RMW_IMPLEMENTATION`, the old `~/ros2_ws` line).
- Verified in the sandbox: 139 tests, 0 failures; sim_integration 5/5 PASS.
- Left: Apon re-records the bench bag with the fixed script; then T-101 bench part is done.

### 2026-11-29 · T-101: timed sign-check run (90 s, CSVs) analysed
- Link: 0 CRC errors in 23400 packets, rates 199.9/50/50/5 Hz, clock +4.3 ppm (MEASURED).
- Pitch: nose up -> pitch -10.1 deg (t 24-27 s). PASS.
- Roll: the "lower the right (+y) side" segment gave roll -17.5 deg; raw accelerometer agrees
  (FLU ay -2.97 m/s^2 -> the unit's +y side was up). Attitude/accel consistency 0.05 deg, so
  not a conversion error: per the VN-200's own axes its -Y side went down. Asked Apon which
  side he lowered (label check). Open.
- Full turn: not done (heading moved ~35 deg; unit flipped upside down at t 34-38 s instead).
- Magnetometer, MEASURED: compensated == uncompensated in all 4499 samples -> this unit applies
  no hard/soft-iron correction; must be calibrated where it is mounted (HSI, before T-111).
  |B| 119 uT at the first bench spot, 85 and 75 uT at later spots, 44 uT when lifted (first
  run's spot: 43 uT): a local source ~2-3x Earth's field. There, magnetic heading was ~10 deg
  from the VN-200 heading (which held at 335 deg): a bench-scale preview of D-004's concern.
- Left: Apon's answer on the roll side; redo the turn at a spot that reads 40-46 uT; step 4.
- Decision (Apon, 01:56): skip the roll recheck and the full turn for now; roll sign assumed
  correct (NOT verified). Re-verified after mounting (step 3/4: rock the boat, watch
  `base_footprint -> base_link`); the full turn becomes part of the HSI calibration.

### 2026-11-29 · T-101: step 2 full output: link and static magnetometer good; sign checks not done
- udev cleanup done: `/dev/ttyUSB0` `crw-rw---- root dialout`, `/dev/vectornav` gone. PASS.
- Unit: VN-200T-CR hw rev 3, s/n 0100105908, firmware 2.1.0.0; connected through its serial
  port 1 (detected). 40 s at 921600: imu 199.9, INS 49.9, mag 49.9, GNSS 5 Hz; 0 CRC errors in
  10401 packets; latency timer 1 ms; clock +2.9 ppm, 0.52 ms jitter removed (MEASURED).
- Static 34 s (indoors, no fix, INS NOT_TRACKING as expected): roll -3.9, pitch +1.8 deg (bench
  surface not level), grav 0.0-0.1 deg, |a| 9.823; |B| 42.6-43.1 uT; mag-hdg - hdg within
  ~0.4 deg (MEASURED). Last 5 s: fast tumbling (roll to +-135 deg), |B| up to 59.4 uT,
  mag-hdg vs hdg up to 33 deg apart -> verdict spread 7.2 deg; explained by timing (mag sample
  up to 20 ms older than attitude), the VN-200 heading leaning on gyros in fast motion, and a
  magnetic disturbance. New unit test: tilt-compensated heading exact (<0.01 deg) over roll
  +-180, pitch +-80 (2000 attitudes), so not the formula.
- Not done: the roll/pitch sign checks and a slow full turn (1 line per second cannot show
  the direction of fast moves). Redo with a timed 90 s procedure, CSVs recorded.

### 2026-11-29 · T-101: step 2 probe PASS on the real VN-200; leftover udev rules
- Apon, Jetson, commit 67746fc: `vn200_probe --seconds 40` -> `RESULT: PASS` (E-013 fix works
  on hardware). Full output (detected port, sign checks, magnetometer) not pasted yet.
- Cause of `crw-rw-rw-` found: leftover rules in `/etc/udev/rules.d` from earlier setups, not
  in the repo: `99-vectornav.rules` (every FTDI 0403:6001 -> `/dev/vectornav`, `MODE:="0666"`
  locks permissions), `99-boat.rules` (this cable, serial AV0M7L3M -> `/dev/vectornav`, 0666),
  `99-rplidar.rules` (every CP2102 10c4:ea60 -> `/dev/rplidar`; RPLIDAR no longer used, and
  CP2102 is common on GNSS boards: risk for T-103). Advised moving all three to
  `/etc/udev/rules.d.disabled/`.
- `setup_vn200_host.sh` now lists other rules matching the adapter's vendor:product (tested
  on a copy of Apon's rules: flags exactly the two VectorNav ones; silent when none).
- Left: full probe output; udev cleanup check; step 4 (ROS) + bench bag.

### 2026-11-29 · T-101: step 1 PASS; first real probe run -> E-013 fixed
- Step 1 (Jetson, real unit): `/dev/ttyUSB0` (FTDI: latency timer file present), setup script,
  reboot: in `dialout`, `/dev/asv/vn200 -> ../ttyUSB0`, latency timer 1 ms. PASS. Notes: the
  tty is still `crw-rw-rw-` (another udev rule widens the mode; harmless, to check); device
  nodes dated 1970 (no clock at boot; NTP synced afterwards, `timedatectl` OK).
- Step 2, first run: unit answered at 115200, switched to 921600, then refused output 1:
  `VNWRG,75,3,4,11,1129,100: insufficient baud rate` -> E-013. Fix: detect the VN-200 serial
  port the cable is on (`async_port: 0`, new default) and send only there; better errors for
  forced ports; simulator models both ports and refuses what a port cannot carry.
- Verified (sandbox, as non-root): probe vs simulator for async_port 3 (reproduces the real
  error + hint), 0 on port 1 and on port 2 (detected, PASS), 2 on port 2 (PASS), 1 on port 2
  (refused + hint); `sim_integration.py` 5 checks PASS (new: serial port 2, both ports
  refused); ROS launch `sim:=true`: port detected, imu 200, mag 50, pressure 10 Hz; 138 tests,
  0 failures.
- Left: Apon reruns step 2 (probe with the sign and magnetometer checks), then step 4.

### 2026-11-29 · T-101: step 0 PASS on the Jetson
- Apon, Jetson, commit 83eeb7c: VN-200 `sim_integration.py` clean link (1593 samples, 4.7e-6
  deg), magnetometer (398 samples, heading 0.0 deg, |B| 8.3e-7 G), corrupted link (1570) all
  PASS. E-012 fix confirmed on the Jetson as a normal user.
- Left: step 1 host setup with the real unit (USB), step 2 probe, step 4 ROS + bench bag.

### 2026-11-29 · T-101: E-012 found and fixed (port reopen EBUSY for non-root)
- With the error now shown, Apon's Jetson run said: after the reset, `open .../vn200_sim:
  Device or resource busy`. Reproduced in the sandbox as a non-root user (`useradd tester`):
  same message. Cause and fix in E-012.
- Verified: new `test_serial_port.cpp` (2 tests) fails without the fix (exclusive flag still 1
  after close) and passes with it; `sim_integration.py` as the non-root user: clean,
  magnetometer, corrupted link PASS; vn200_driver 45 tests; repo 138 tests, 0 failures.
- CI: new step runs the VN-200 simulator integration as a non-root user.
- Left: Apon reruns step 0 on the Jetson, then steps 1-4.

### 2026-11-29 · T-101: VN-200 sim integration fails on the Jetson (E-012)
- Apon, Jetson, step 0: `sim_integration.py` crashed with `FileNotFoundError: probe.csv` after
  the simulator logged the reset, so the probe exited after configuring and before streaming.
  The script hid the probe's output, so the cause is not known yet.
- Fixed in the repo: `sim_integration.py` now prints the probe's rc and output, plus a rebuild
  hint for a stale binary, and fails instead of crashing (checked with the old probe binary:
  shows `unknown argument --mag-csv`). Also fixed a signed overflow in
  `Processor` (attitude age computed before checking that an attitude exists; UB, harmless
  in practice).
- Not reproduced in the sandbox: PASS with Release build, with ASan + UBSan (no findings),
  and with the sim and probe on one CPU core next to 3 busy loops.
- Left: Apon reruns step 0 after pull + rebuild and runs the probe by hand against the sim;
  then fix E-012.

### 2026-11-28 · T-101: VN-200 magnetometer + full data logging; Jetson bring-up started
- Apon: VN-200 on USB (USB-serial cable) with its own GNSS antenna (Q-007 resolved); OAK-D LR
  already running through ROS.
- Driver: binary output 2 (50 Hz) now carries the magnetometer, compensated and
  uncompensated (packet 62 -> 88 bytes, link load 18.8 -> 20.2 % at 921600, 40 % at 460800);
  the 200 Hz packet is unchanged. New topics `/vn200/mag`, `/vn200/mag_uncompensated`
  (`sensor_msgs/MagneticField`, tesla, FLU), `/vn200/pressure`, `/vn200/temperature` (were
  decoded but not published). Parameter `outputs.magnetometer` (default true). Core:
  `frames::magneticHeadingRad` (tilt-compensated, roll/pitch only), `compassFromEnuYaw`,
  `MagSample`/`EnvSample`, `|B|` in health and diagnostics. Probe prints `hdg`, `mag-hdg`,
  `|B|`, checks the magnetometer rate and reports mag-vs-VN heading offset; `--mag-csv`,
  `--no-mag`. Simulator: uncompensated field with a hard-iron offset.
- `scripts/record_vn200.sh <label> [extra topics]`: every VN-200 topic + `/tf`,
  `/diagnostics` to `data/bags/` (MCAP, zstd_fast).
- Verified in the sandbox: vn200_driver 43 tests (new: output layout, magnetic heading at
  random tilts and declinations, FLU conversion + stale-attitude guard, pressure); full repo
  136 tests, 0 failures, 1 skipped; `sim_integration.py` PASS: clean link (attitude error
  4.7e-6 deg), magnetometer (398 samples, heading error < 1e-4 deg, |B| and hard-iron
  exact), corrupted link. `vn200.launch.py sim:=true`: imu 200.2, mag 50.0,
  mag_uncompensated 50.0, pressure 10.0, temperature 10.0 Hz; `check_repo` clean.
- Also: `CLAUDE.md` sandbox install adds `py-opencv` (asv_viewer tests failed to import
  `cv2` without it) and notes E-011.
- Left: Jetson steps 0-4 with exit checks (Apon running 0-1 now), then 2-min bench bag;
  steps 3 and 5 need the boat; heading study T-111 after T-103.

### 2026-11-28 · Jetson set up; OAK-D LR on the bench
- Jetson: JetPack 7.2.1 (R39.2.1, noble), `install_ros2_jazzy.sh`, clone, rosdep, build: OK.
  Hit E-006 (fixed in repo) and a duplicate ROS apt source (`ros2.list` next to the
  `ros2-apt-source` package's `ros2.sources`; removed `ros2.list`).
- `sim_integration.py` (OAK) on the Jetson: behaviour checks PASS, rate checks FAIL (E-008).
- `setup_oak_host.sh` OK (camera first enumerates as the bootloader at 480 Mbit/s: normal).
- `oak_probe`: model, link USB SUPER_PLUS, sensors, calibration, colour 30 fps / 42 ms, chip
  42 C all PASS; depth latency FAIL at 15 fps -> experiments -> C-012 (10 fps). Measured
  numbers in `docs/sensors/oak_d_lr.md` ("Measured on our unit").
- Repo: depth rate and latency checks changed (C-012), simulator lightened (E-008); oak_tools
  39 tests pass and OAK `sim_integration.py` PASS in the sandbox after the change.
- Depth accuracy attempts: first runs measured whatever sat in the centre box (same ~2.1 m
  at "3 m" and "8 m"; then 2.87 m / 3.67 m with the camera not moved between runs). Not a
  camera fault; method: tape-measured distance to a textured wall, centre box clear, good light.
- Apon asked for a live view -> `asv_viewer` (C-013, T-110): 11 unit tests; with the simulated
  camera in the sandbox: page, MJPEG, hover depth, pinned point, centre box, status all work.
  Full repo: 23 packages, 132 tests, 0 failures.
- E-009 fixed (H.265 colour 30.8 Hz / 39 ms through ROS). New: E-010 (ROS depth ~4 fps, 2.6 s
  old). Added `scripts/oak_ros_check.py` (streams through ROS) and `scripts/oak_stereo_ab.py`
  (stereo-setting A/B), both tested against the simulated camera.
- After C-014 Apon reports the full launch (`oak.launch.py viewer:=true`, H.265 colour +
  decoder + depth) "worked quite well". First `oak_ros_check` run showed zeros only because it
  ran before the driver finished starting (10-20 s): wait for "Driver ready!".
- Left for T-102 (daylight): depth accuracy against a tape-measured textured wall with the
  viewer's centre box, unplug test, 2-min bench bag, an `oak_ros_check.py` table for the record.

### 2026-11-27 · Repo on GitHub, CI green
- Apon created `arkoacharya/asv` and connected GitHub to Claude; Claude pushed the 4 commits
  (full history). First CI run (ros:jazzy container: repo checks, rosdep, build, test) passed.
- Resolved Q-011 and E-004. Left in T-003: ROS + build + sim demo on laptop and Jetson.

### 2026-11-27 · Repo assembled; starting order written
- Apon: nothing set up locally yet. He uploaded the OAK chat's output (`asv_oak.tar.gz` = repo
  with the VN-200 and OAK-D LR commits; the `.patch` is the same OAK commit; the doc matches
  `docs/sensors/oak_d_lr.md`).
- Applied the skeleton with `apply_overlay.sh` (87 files created, `.gitignore` merged, root
  README merged by hand), added short READMEs to the 7 existing packages, wrote
  `docs/GETTING_STARTED.md` (the step-by-step order from zero to first water run).
- Verified: see section 5 (22 packages, 121 tests, both simulator integrations PASS).
- Resolved Q-012. New: E-005 (sandbox linker), section 15 corrected.

### 2026-11-27 · Repo skeleton, conventions, project memory
- Built as an **overlay** for `~/asv` (E-004): 15 new packages (`asv_common` implemented;
  `um982_driver`, `safety_mcu_bridge`, `asv_localization`, `asv_perception`, `asv_world_model`,
  `asv_control`, `asv_guidance`, `asv_planning`, `asv_safety`, `asv_skills`, `asv_mission`,
  `asv_comms`, `asv_sim`, `asv_tools`: 14 buildable skeletons with full READMEs).
- Added: `docs/conventions.md`, architecture snapshot, package README template, CI workflow,
  `docker/Dockerfile.dev`, `tools/check_repo.py`, the DP study under `tools/studies/`,
  `firmware/safety_mcu/`, `models/` and `data/` READMEs, this file, `CLAUDE.md`,
  `apply_overlay.sh` (copies only missing files, merges `.gitignore` and `CLAUDE.md`, commits on a branch).
- Verified in a cloud sandbox (RoboStack ROS 2 Jazzy): `colcon build` of all 15 packages and
  `colcon test`: 32 tests pass (asv_common), skeleton import tests pass; `check_repo.py` clean.
- Left: T-003 (merge into the real repo), then T-103.

### 2026-11-27 · Station keeping / wave rejection study
- 3-DOF OmniX simulation, 5 controller variants, hold/push/GNSS-jump and path scenarios,
  moderate and heavy waves, wave-filter bandwidth sweep. Result -> C-008.

### 2026-11-27 · OAK-D LR integration (separate chat)
- Luxonis driver config, `component_runner`, `oak_tools` (monitor, horizon AE, probe, fake
  camera), launch files, host setup; 84 tests; sim integration PASS. -> D-009, C-009, E-002, E-003.

### 2026-11-21 · rx26_asv review (Team Inspiration, RobotX 2026)
- Strengths adopted -> C-001, C-002, C-003, C-005, C-006, C-007.

### 2026-10-13 · VN-200 integration (separate chat)
- Own driver, `attitude_tf`, probe, simulator, launch, host setup; 45 tests. -> D-008.

### 2026-10-13 · Architecture document (Tasks 1, 2, 3, 5)
- After reviewing the Team Inspiration RoboBoat 2025 repo; deep research. -> D-001...D-016.

### 2026-10-04 · Handbook and champion TDR analysis; hardware review
- Must-have component list for Tasks 1, 2 and 5; GNSS vs GPS vs RTK, PPS explained; UM982
  recommended for dual-band position + dual-antenna heading; 3D LiDAR; OmniX chosen (D-003).

---

## 10. Error log

### E-001 · ROS apt repository and Docker Hub blocked in Claude cloud sandboxes
Observed 2026-11 in sandbox sessions. `packages.ros.org` refused, no Docker daemon. Fix: ROS 2
Jazzy from RoboStack (micromamba, conda env `ros`), system `g++` 13 for compiling; see
`CLAUDE.md`. Status: workaround in use. Lesson: GitHub CI uses the official ROS image, so
sandbox-only quirks never reach the boat.

### E-002 · Generic component container comes back empty after a respawn
Observed in the OAK chat. Reloading the component from launch raced with DDS still advertising
the dead container's service (failed on the 1st respawn, and on the 2nd with a delay). Fix:
`component_runner` creates the component in `main()`; came back 3 of 3 times in 2-5 s.
Status: fixed. Lesson: any driver that must survive a crash runs through `component_runner`.

### E-003 · Luxonis driver cannot output raw and H.265 colour at once
Observed in the OAK chat. Fix: H.265 by default (logs = detector input), raw with `rgb:=raw`.
Status: open until T-502 measures detector recall on raw vs decoded frames; if raw wins, the
detector moves into the driver's process.

### E-004 · Claude sessions cannot reach the real repository
Observed 2026-11-27: `~/asv` lives on Apon's machine, GitHub is not connected to Claude. Fix:
this session delivered an overlay + `apply_overlay.sh` instead of editing the repo. Status:
resolved 2026-11-27 (GitHub). Earlier: Apon uploaded the repo and it is assembled; fully resolved when GitHub is
connected (Q-011): resolved 2026-11-27, repo on GitHub. Lesson: every session starts from the latest repo (GitHub or upload) and
hands back a patch or tarball, never a parallel copy.

### E-010 · Depth through the ROS driver at ~4 fps and ~2.6 s old (probe: 10 fps, 155 ms)
Observed 2026-11-28 with `scripts/oak_ros_check.py`: in both colour modes `/oak/stereo/image_raw`
4.2 Hz (2.4 with raw colour), age p50 ~2600 ms, 65 % valid pixels; colour H.265 30.8 Hz /
39 ms (E-009 fix confirmed); `component_runner` 3 % CPU, so the stereo engine on the camera is
the bottleneck (~11 frames queued). Ruled out from the driver source (kilted branch): input
size/rate (driver requests 1280x800 @ stereo.i_fps like the probe), alignment source (same
colour output), host load. Remaining differences vs the probe: decimation filter (used only
to set the output size), disparity width (driver default DISPARITY_96), distortion
correction, confidence / LR thresholds, preset handling. Next: `scripts/oak_stereo_ab.py`
measures each variant. Result (Jetson, our unit, H.265 colour):

| variant | depth rate | age p50 | valid |
| --- | --- | --- | --- |
| baseline | 3.5 Hz | 2623 ms | 65 % |
| stereo fps 5 | 3.8 Hz | 2631 ms | 67 % |
| **decimation filter off** | **9.9 Hz** | **234 ms** | 65 % |
| disparity width 64 | 4.1 Hz | 2660 ms | 69 % |
| all post-filters off | 8.4 Hz | 234 ms | 63 % |
| distortion correction off | 3.8 Hz | 2600 ms | 65 % |
| LR check off | 4.2 Hz | 2622 ms | 65 % |
| subpixel off | 3.2 Hz | 2699 ms | 72 % |
| preset FAST_ACCURACY | 9.0 Hz | 422 ms | 52 % |

Cause: the decimation filter (enabled at factor 1 only to set a 1280x800 output size). Fix:
C-014. Status: fixed; Apon confirmed 2026-11-28 ~03:50 that the camera now runs well through
ROS with the viewer (numbers from `oak_ros_check.py` not captured yet). Lesson: a "no-op" filter is
not free; measure every setting that exists for a side effect.

### E-009 · Luxonis driver segfaults on the first H.265 frame when exposure offset is on
Observed 2026-11-28, first run of the ROS driver with our unit: "Driver ready!", then exit
code -11 every 5 s (respawn loop); viewer showed "no data yet". gdb backtrace:
`ImagePublisher::publish -> ImageConverter::toRosMsgRawPtr(EncodedFrame) -> getRosHeader(...,
CameraExposureOffset) -> ImgFrame::getTimestamp(offset) -> Buffer::getTimestamp` SIGSEGV: the
exposure-offset path treats the on-camera-encoded `EncodedFrame` as an `ImgFrame`. Fix:
`rgb.i_add_exposure_offset: false` (depth keeps it). Cost: colour stamps at the device's
default capture time, <= 1.5 ms from mid-exposure with the 3 ms cap. Status: fix pushed,
recheck on the Jetson; worth reporting upstream (depthai-ros). Lesson: the probe proves the
camera, not the ROS driver; every driver setting needs one real run.

### E-008 · OAK simulator too slow on the Jetson (8 / 4 Hz instead of 10 / 5)
Observed 2026-11-28: `sim_integration.py` on the Jetson failed only its rate checks, also in
the highest power mode. Cause: `fake_oak` renders in Python on one CPU core; at 960x600 a
colour frame costs ~130 ms even on a desktop core. Fix: simulator renders 640x400 colour /
320x200 depth (sensor-pixel exposure region and stereo noise model unchanged). Status: fixed
in the repo; recheck on the Jetson.

### E-007 · OAK-D LR depth 400-450 ms late at 15 fps
Observed 2026-11-28 with `oak_probe` on our unit: depth p50 454 ms (constant), colour 42 ms.
Ruled out: host-side queues (the probe drains them), colour/depth rate mismatch (rgb 15 fps
still gave 391 ms). Cause: stereo engine saturated at 15 fps with our settings (asking 30 gave
15 and 7 % drops), so each frame waits behind ~6 in its input queue. Fix: C-012 (10 fps:
155 ms, no backlog). Lesson: a processor run at its limit adds a full queue of latency
without dropping anything; measure latency, not only rate. The probe now fails above 300 ms
and the ROS monitor errors above 400 ms.

### E-006 · `rosdep` fails: "Cannot locate rosdep definition for [ament_python]"
Observed 2026-11-28 on the Jetson (first `rosdep install`). Cause: the three Python skeleton
packages declared `<buildtool_depend>ament_python</buildtool_depend>`; `ament_python` is a
build type, not a rosdep key. CI missed it because it ran `rosdep install -r` (continue on
errors). Fix: line removed; CI now runs rosdep without `-r`, so an unresolvable key fails the
build. Status: fixed. Lesson: CI must be at least as strict as a fresh machine.

### E-005 · Sandbox build: linker cannot find `lttng-ust`; RoboStack env missing packages
Observed 2026-11-27 building the full repo in RoboStack with the system compiler:
`ld: cannot find -llttng-ust` (component_runner) and `diagnostic_updater` not found
(vn200_driver). Cause: system `ld` does not search the conda env's `lib/`; `ros-base` lacks
some dependencies. Fix (sandbox only, `CLAUDE.md` section 3): `LDFLAGS` with the env's `lib`,
and install `ros-jazzy-diagnostic-updater`, `xacro`, `robot-state-publisher`, `tf2-ros-py`,
`ffmpeg-image-transport-msgs`, `eigen`, `numpy`. Status: fixed. Not relevant on the Jetson
(apt + rosdep).

---

### E-011 · `ros2 topic hz/echo` see nothing in the Claude sandbox
Observed 2026-11-28 (T-101): with `vn200.launch.py sim:=true` running, `ros2 topic hz` and
`echo --once` reported "not published yet" even with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`
(`ros2 topic list` worked with it). Cause: sandbox networking/DDS discovery, not the driver.
Fix: check rates with a small rclpy subscriber (got 200/50/10 Hz). Status: workaround, sandbox
only. Lesson: a missing topic in the sandbox is not evidence of a driver bug; on the Jetson
the CLI is the exit check.

### E-012 · VN-200 probe cannot reopen its port after a reset: "Device or resource busy"
Observed 2026-11-29 (T-101, step 0, Jetson, normal user). The simulator logged the reset,
then the probe exited without writing its CSV; the script hid the probe's output and crashed
reading the CSV. With the output shown: `open .../vn200_sim: Device or resource busy` right
after "saved new settings ... reconnecting". Cause: `SerialPort::open` sets `TIOCEXCL`, which
is a property of the tty, not of our fd; the simulator holds the pty slave open, so the flag
survived our `close()` and blocked our own reopen. Root bypasses `TIOCEXCL`, so the sandbox
and CI (both root) never saw it. The same reopen happens in the ROS driver after a reset or a
link error, so it could also hit the boat whenever anything else holds the tty. Fix:
`SerialPort::close()` clears it (`TIOCNXCL`) first; regression test with `TIOCGEXCL`; the
script prints the probe's output; CI runs the simulator test as a non-root user. Status:
fixed; confirmed on the Jetson 2026-11-29 (step 0 PASS). Lessons: run hardware-facing tests as the user the
boat runs as; a test harness must print what its subprocess said when it fails.

### E-013 · VN-200 refuses outputs: "insufficient baud rate" on its other serial port
Observed 2026-11-29 (T-101, step 2, first run with the real unit over USB): after the switch
from 115200 to 921600 the unit rejected `VNWRG,75,3,4,11,1129,100`. Cause: `async_port: 3`
sends every output to both VN-200 serial ports, and the baud change applies only to the port
it is sent on; the other port stayed at its factory 115200, which cannot carry 66 bytes at
200 Hz (13.2 kB/s vs 11.5 kB/s). The simulator modelled one port, so it accepted the same
setting. Fix: detect our port (D in `docs/sensors/vn200.md`, "Output port"), default
`async_port: 0`; simulator models both ports with their own baud and refuses what a port
cannot carry; `sim_integration.py` checks port 2 and the refusal. Status: fixed in the repo,
recheck on the Jetson. Lesson: a simulator that is more permissive than the device hides
configuration bugs; model the device's refusals, not only its happy path.

### E-014 · Sandbox: `colcon build --symlink-install` fails for Python packages in RoboStack
Observed 2026-11-29 (T-103 sandbox): `oak_tools` failed with `error: option --editable not
recognized` (setuptools in the conda env); `attitude_tf` aborted with it. Fix: build without
`--symlink-install` in the sandbox (as `CLAUDE.md` section 3 shows). Status: workaround,
sandbox only; the Jetson uses apt's setuptools. Lesson: follow the sandbox recipe literally.

### E-015 · UM982 R4.10Build25623: reply checksums not as the manual says; UNILOGLIST unchecked
Observed 2026-11-29 (T-103, Jetson): the receiver answered every command, but the driver
rejected the replies ("did not answer 'UNLOG'"), so CONFIG/MODE/UNILOGLIST read empty. Raw
capture: `$command,UNLOG,response: OK*01` and `$CONFIG...*hh` XOR the leading `$` too; `#MODE...*hh`
is a 2-digit XOR including `#` (not CRC32); `#UNILOGLIST` has no checksum, `<` lines, then an
empty line. Fix: framer accepts either XOR variant and an unchecked UNILOGLIST only (every other
frame still checked); tests use the captured bytes; simulator speaks the same way; probe
`--raw --send CMD` shows the receiver's own bytes. Status: fixed in the repo, recheck on the
Jetson. Lesson: build the parser's tests from a capture of the real device, not the manual; give
every bench tool a raw mode from the start.

### E-016 · UM982 before its first fix: week 1 with an unlisted time status; log list not read
Observed 2026-11-29 (T-103, step 2, Jetson, no antennas). The probe counted 400 of 400
solutions at FINE time while printing `time ?`, and host minus GNSS +1479399133085 ms (46.9
years: epochs at GPS week 1, as the ASCII headers `UNKNOWN,1,462000` also show). Cause:
`timeIsFine` was `status >= 160`, so an unlisted value passed, and only `week > 0` guarded the
week. Effect on the boat would have been: fixes and the chrony feed accepted with 1980 epochs
once a solution existed. Fix: an explicit list of FINE values and `week >= 2300`
(`Header::epochUsable`), used by the processor, node and probe; test with week 1 at statuses
160 and 255. The raw capture then showed the status byte: **201**, while
the ASCII header says `UNKNOWN` (now named UNKNOWN, never fine; simulator default). Second
symptom: `UNILOGLIST gave no readable answer`. First guess (list arriving after the 300 ms
quiet gap) was wrong: `--raw` shows the list 33 ms after its OK. Real cause: every list line is
`<`, a **TAB**, the entry, a trailing space; the framer rejected the TAB as binary. My earlier
"captured" test had spaces (the paste had expanded the TABs). Fix: TAB allowed in `#` logs only;
test from the raw bytes with binary frames around it; simulator sends TABs. The 2 s wait for
the list stays (harmless). Status: fixed in the repo, recheck on the Jetson. Lessons: validate
every field against what is physically possible; match a status enum by its listed values,
never by a range; build tests from a hex/raw capture, never from text a terminal or a paste
may have reformatted.

### E-017 · Console's recording orphaned when the console was stopped with SIGTERM
Observed 2026-11-30 (T-112, sandbox): `timeout` (SIGTERM) ended the console node; its `ros2 bag
record` child (own session) kept running and the bag had no `metadata.yaml`. Cause: rclpy
handles SIGINT only, so SIGTERM skipped `App.stop()`. Fix: SIGTERM raises KeyboardInterrupt in
`console_node.main`, the same cleanup as Ctrl-C; verified: `metadata.yaml` + `console.json`
written, no leftover recorder. Status: fixed. Lesson: anything that owns child processes
handles SIGTERM (systemd and `ros2 launch` stop with it).

### E-018 · OAK-D LR firmware crash after ~100 s of streaming (raw colour mode)
Update 2026-12-11 (viewer chat, Apon's measurements in raw mode): colour 18.5 Hz (expected 30),
depth 6 Hz (10), age colour ~81 ms, depth ~210 ms; `/oak/status` 8 restarts, 12 outages in one
run; 9 crash dumps that day; chip 43 C. Three test launches (H.265, raw colour only, raw short)
all showed `X_LINK_ERROR` on every stream then "Device has crashed" 4-30 s after "Driver
ready": a camera-side crash, not raw mode or depth. Config unchanged since 2026-11-29 (worked
2026-11-28); extra power did not help. Hypotheses: horizon_ae exposure-region updates (~2/min)
hit a firmware bug; marginal 10 Gbps USB link; a depthai/firmware version change. Asked of
Apon (open): `~/oak_crashdumps.tgz`; `dpkg -l | grep -i depthai` + apt history; two 3-min H.265
tests, T1 `horizon_ae:=false`, T2 `i_usb_speed: SUPER`, time to first `X_LINK_ERROR`.
Observed 2026-11-30 03:23 on the Jetson (`oak.launch.py rgb:=raw viewer:=true`): normal start,
then after ~100 s `X_LINK_ERROR` on all streams at once, watchdog closes the link, on reconnect
"Device ... has crashed", crash dump in `~/.cache/depthai/crashdumps/.../crash_dump_2026-11-30_03_23_40.tar.gz`.
Recovery then looped (`Couldn't open stream`, `MessageQueue was closed`); stopped by the user
after ~10 s (Ctrl+Z: the launch stayed suspended, holding the camera), so whether it recovers
alone is unknown. Device name 1.2.3 -> 1.2.2 (another USB port than 2026-11-28). Candidates:
USB power brown-out (LR up to 4.5 W, the port's limit; raw mode is the heaviest load) or a
firmware fault with raw colour + 1920x1200 aligned depth. Needed: the crash dump, `dmesg`
around 03:23, how the camera is powered; then a fix and a 30-min soak in H.265 mode counting
`/oak/status` outages/restarts, plus a forced unplug. Status: open. Raw mode was only a
workaround; H.265 is the boat mode.

### E-019 · Console process registry named the sensor drivers by short names
Reported 2026-11-30 by the other chat (code reading). `processes.yaml` had `/vn200`, `/um982`;
the drivers are `/vn200/vn200`, `/um982/um982`. Effect: a driver started from a terminal showed
*stopped* in the System view, and (worse, found while fixing) the console would have started a
second copy on the same serial port, because its start check saw only its own processes. The
console's simulator used the same short names, so the tests agreed with the mistake. Fix:
full names; `devices` map + graph check before every start; a test parsing the launch files.
Verified against the real node and the sensor simulators. Status: fixed. Lesson: a fixture
written from the same assumption cannot test that assumption; check names against the source
of truth (the launch files).

### E-020 · Telemetry at a quarter of plan for ~36 s after every MAVROS start
Observed 2026-11-30 (T-105, sandbox, Rover 4.7.2 SITL): with MAVROS's default plugins,
`/mavros/rc/in` 5 Hz and ATTITUDE 2.5 Hz after `set_message_interval` returned success; full
rate only after "PR: parameters list received" (1291 params, 36 s). Cause (ArduPilot
`GCS_Common.cpp`): while a parameter list is being sent on a port, every stream interval on
that port is multiplied by 4 (same for mission and FTP transfers). Effect on the boat: slow RC
takeover detection for half a minute after each MAVROS (re)start. Fix: `param` (and `ftp`,
`waypoint`) not in the MAVROS allowlist; parameters over the tools port (C-018). Verified:
STREAMING at plan within ~12 s. Status: fixed. Lesson: a tool that reads "all parameters" on
connect costs bandwidth on the port it uses; measure rates after connect, not just at steady state.

### E-021 · pixhawk_monitor crashed on its first change of level
Observed 2026-11-30 (T-105, sandbox, against SITL): respawn loop, `ValueError: Logger severity
cannot be changed between calls`. Cause: one logging call site chose `info/warn/error` from a
list; rclpy binds a severity to each call site. Fix: one call site per severity. Status: fixed;
the monitor ran 60+ s through DISCONNECTED -> CONFIGURING -> STREAMING and a simulated FCU
reboot. Lesson: run a new node through every state it can report before calling it done.

### E-022 · Console showed no camera while the bench viewer did; restart and WB names wrong
Observed 2026-11-30 17:07 on the Jetson (Apon): picture on the viewer (8080), none on the
console. Cause: the console read one fixed topic, `/oak/rgb/image_decoded`, which exists only
in H.265 mode with a decoder; the viewer switches to `/oak/rgb/image_raw` with `rgb:=raw` (the
mode of E-018), the console did not. A decoder running in raw mode makes it worse: a publisher,
never a frame. Found with it (Q-019 output + driver source): restart called
`stop_camera`/`start_camera` (the driver has `stop_driver`/`start_driver`); profiles switched
manual white balance on although `r_whitebalance` is declared only when that switch is on at
start, so the driver would apply an uninitialised value. Fix: colour source chosen by what
delivers frames (`core/image_source.py`), the reason shown under NO CAMERA; driver service
names; switches without their value refused; simulator made to lack `r_whitebalance` like the
camera. Verified in the sandbox against the simulated camera in raw mode with an idle decoder
topic. Status: fixed in the repo; check on the Jetson. Lessons: the earlier sandbox check ran
the console against `fake_oak`, which never publishes the decoded topic, so the camera-view
check could not stand for the boat mode either way; check every mode the camera launch has. A
"parameter not on this node" is not harmless when another parameter reads it.

### E-025 · Full-size raw frames mostly lost between ROS processes with default DDS settings
Observed 2026-12-11 (T-110, sandbox): a 30 Hz 1920x1200 bgr8 publisher, a plain rclpy
subscriber received 3-7 frames/s on Fast DDS (the Jetson CLI was seen on Fast DDS, 2026-11-29),
1.8 on Cyclone with Ubuntu's 208 KB `rmem_max` (normal user), 0.5 at 5 Hz publishing: not a
CPU limit (deserialising a frame takes 2.2 ms). Cause: each 6.9 MB frame is hundreds of UDP
fragments under best-effort QoS; the receive socket buffer overflows and one lost fragment
loses the frame. Affects every process reading `/oak/rgb/image_raw` in `rgb:=raw` (viewer,
console, recorders). Fix: D-021 (30.1 of 30 frames/s). Status: fixed in the repo; run
`setup_dds_host.sh` on the Jetson. Lessons: the simulated camera renders only 1-2 frames/s in
the sandbox, which hid this; test transport with a fast publisher of real-size frames. Also:
root can exceed `rmem_max` (SO_RCVBUFFORCE), so buffer tests must run as a normal user.

### E-026 · Video recording fails on the Jetson: JetPack 7.2's ffmpeg has no libx264 or swscale
Observed 2026-12-11 21:18 (Apon: viewer video "doesn't record", errors after Record). Cause
(NVIDIA forum threads on R39.2): the `jetson/ffmpeg r39.2` repo's `7:8.0.1-nvidia1` wins over
Ubuntu's `7:6.1.1-3ubuntu5` through the JetPack pin (priority 600) and is configured
`--disable-gpl --disable-swscale --disable-everything`; an earlier `7:8.0.1-nvidia` build had
libx264 and swscale. Affects every software encode (viewer MP4, console re-encode; the Orin
Nano has no hardware encoder). Fix: `setup_ffmpeg_host.sh --fix` + the viewer's start-up check.
Status: fixed in the repo; run on the Jetson. Lessons: test the exact command on the target, at
start, and say what is missing; the sandbox's ffmpeg (conda) said nothing about the Jetson's.

### E-023 · Console buttons lost clicks: panels rebuilt at 5 Hz under the mouse
Observed 2026-12-11 on the Jetson (Apon): *Record video* "just stays there". Cause: panels that
follow the boat rebuilt their DOM on every state frame (5 Hz); a button replaced between mouse
down and up never receives the click (reproduced: 3 of 4 clicks lost at 150 ms; the length
dropdown would close by itself). The same pattern held for *Take control*, *Abort*/*Release*,
bag *Start recording*, the competition-mode switch and process buttons. My earlier browser
checks used instant clicks, so they passed. Fix: `ui.held()` guard + build-once widgets (console
README, design decisions). Status: fixed in the repo; recheck on the Jetson. Lesson: test a UI
with the timing a person has (press-hold-release), and never rebuild controls on a data tick.

### E-024 · Video "no camera keyframe within 3 s" with the camera streaming in raw mode
Observed 2026-12-11 11:34 on the Jetson (Apon, *Camera H.265 only*). Cause (depthai-ros
source, `img_pub.cpp`): in raw mode the driver publishes with `image_transport`, which also
advertises `/oak/rgb/image_raw/ffmpeg` for the installed ffmpeg plugin: an encoder that runs
inside the camera driver, on the CPU, only once someone subscribes. The recorder saw an
FFMPEGPacket publisher and took it for the camera's own H.265 (published only in the H.265
mode, by a plain publisher, with flags=1 on I-frames). Fix: never subscribe while
`/oak/rgb/image_raw` carries raw images; keyframes also detected from the NAL types; a waiting
error that says whether any packet arrived. Status: fixed in the repo; recheck on the Jetson.
Lesson: a topic's existence is not proof of who fills it or when; image_transport advertises
every installed plugin.

### E-027 · Console camera view black in the H.265 boat mode
Observed 2026-12-11 on the Jetson (Apon): picture only with `rgb:=raw`. Cause: in the boat mode
the camera sends only H.265 packets; the console needed a separate decoder node
(`oak.launch.py viewer:=true` or `console.launch.py decoder:=true`) to have images at all.
Fix: the console decodes the packets itself (`core/stream_decode.py`), as its third colour
source. Verified against a stand-in camera publishing real 1920x1200 H.265 like the driver.
Status: fixed in the repo; check on the Jetson. Lesson: a view that depends on another node
being launched with the right flag will be black the day the flag is forgotten.
Note (P-01, 2026-12-21): the console's decoder scales with ffmpeg (swscale) and its re-encode
uses libx264, so on the Jetson it needs the full ffmpeg from `setup_ffmpeg_host.sh --fix` (E-026)
like the viewer; the console has no start-up check yet (P-08 shared media core).

### E-028 · Camera video: broken frames and a wrong length after a camera dropout
Found 2026-12-11 by the end-to-end test written for Apon's "recording still sucks" (sandbox,
real console node). Three causes: (1) after the camera came back, packets lost while ROS
re-discovered it left P-frames without their keyframe in the file; (2) the elementary stream
had no timestamps, so the conversion at one frame rate made the outage vanish (12 s asked,
8.7 s file); (3) packet callbacks in the console's reentrant callback group ran two at a time
in the multi-threaded executor, so two frames could reach the file swapped (decoder errors at
POC 24/25, not at the gap). Fix: resync at a keyframe after any gap; live `ffmpeg -c copy` with
wallclock timestamps into fragmented MP4 (backup `.h265`); a mutually exclusive callback group
per packet/image subscription. Verified: 3/3 dropout runs clean and the right length. Status:
fixed in the repo. Lessons: test the failure (unplug) not only the happy path; in rclpy a
reentrant callback group does not keep one subscription's messages in order.

### E-029 · Work lost between chats: unpushed fixes and the same error IDs in two chats
Found 2026-12-21 (feature-integration chat). The console chat ended 2026-12-11 with E-023..E-026
fixes "staged locally" in its sandbox, waiting for "commit and push"; the answer never came and
the sandbox is gone, so `main` lacked them while the Project memory described them (Apon's
Jetson ran the old console: black view, recording errors). The same day the viewer chat pushed
its own E-025/E-026 to a branch. Fix: the edits were replayed from the chat transcript (T-007,
61 tests pass); IDs renumbered (E-027, E-028); rules: reserve IDs by pushing a stub to `main`,
push or leave a patch before a chat ends (conventions section 11, CLAUDE.md); `check_repo.py`
warns on IDs defined differently on fetched branches. Status: fixed. Lesson: a sandbox is not
storage; the Project memory saying "done" is not the repo having it.

### E-030 · MAVROS reconnects a vanished serial port only every 30 s
Found 2026-12-21 (T-105, Pixhawk chat, simulator pty under MAVROS 2.16 `relay:=false`). After
the USB device disappears (cable pulled, or any Pixhawk reboot, which re-enumerates USB) the
`mavros_router` retries the endpoint on its periodic reconnect timer (30 s). Measured: 1 s
unplug recovered in ~3 s (lucky timer), 12 s unplug -> first retry failed, link back 23 s after
the replug. On the water that is 30 s without telemetry or overrides after a brown-out reboot.
Fix: `pixhawk_relay` owns the tty and reopens it within 0.2 s; MAVROS talks UDP to it and never
loses its endpoint (C-020). Status: fixed in the repo (sim-verified); bench U4/U5 to confirm.
Lesson: test unplug and reboot of every link, with outages longer than any retry period.

### E-031 · Path progress stalled with the boat exactly on a corner
Found 2026-12-24 (feature-integration chat, guidance unit tests with an ideal boat). At a corner
both legs are the same distance from the boat; the projection kept the earlier leg, whose
velocity feed-forward pointed past the corner, so progress stopped at the corner and the path
never finished. The hull model always cut corners slightly, so the closed loop and the ROS runs
never showed it. Fix: ties go to the later leg (`_project`), test
`test_boat_exactly_on_a_corner_moves_on_to_the_next_leg`. Status: fixed. Lesson: test guidance
with an ideal follower too; a lagging plant hides geometric edge cases.

### E-032 · A test passed because the metric it checked was reported as zero
Found 2026-12-24 (feature-integration chat). The position-only hold returned before computing
`position_error`, so status and results said 0 m; the closed-loop test "position RMS < 0.3 m"
passed. After the fix the same run measured 0.36 m (the observer lag behind D-024). Fix: error
computed first; unit test that an offset shows up. Status: fixed. Lesson: for every metric a test
gates on, also test that the metric moves when the thing it measures does.

### E-040 · The console's view rail hid its last views on a laptop window
Found 2026-12-25 02:02 by Apon (console on the Jetson, Chrome on a Windows laptop): the rail ended at
System; Logs, Record and the new Vehicle view were below the window and the rail could not scroll. Cause:
the rail is fixed to the window with no overflow; with 11 views it needs ~700 px, and a 1080p laptop at 150 %
with the browser and taskbar leaves ~550 px under the header (already short for 10 views). Every browser
check had used a tall desktop window or a phone width (where the rail is a bottom bar that scrolls). Also,
switching views rebuilt the rail, which reset a scrolled bar: the view just tapped vanished from it. Fix:
compact steps by window height, scrolling with edge shades, the rail built once (`buildRail`, `markRail`,
`keepInView`); tested at 8 window sizes (1920x960 to 360x640), all views reached by wheel and key. Status:
fixed (branch `feat/F-01-hold-heading-lock`). Lesson: check a page at the operator's real window (a laptop at
125-150 % scaling, ~1280x600 CSS px), not only a desktop and a phone.

### E-038 · Old overrides moved the thrusters after a MAVROS crash
Found 2026-12-24 (T-203, `sitl_gate.py`). MAVROS killed while driving and restarted: with Fast DDS it was
sometimes handed overrides meant for its predecessor, and the thrusters ran again for 0.5 s after the gate
had let go. Only a second, direct link to the firmware showed it. Fix: the gate sends neutral 0.3 s after the
Pixhawk's data stops; `control_switch.lua` releases the motors after a silence only after 0.1 s of neutral.
Status: fixed (8 kills, both DDS). Lesson: check a stop at the actuator, not in the program that ordered it.

### E-037 · A task never noticed that its lease was gone
Found 2026-12-24 (T-203, `sim_e2e.py`). The renew timer waited for a reply that could only be delivered in its
own callback group, so every renew timed out and `lease.lost` stayed empty: a task kept going after a takeover.
Fix: the reply has its own group (`feature_client.py`); test `test_a_task_learns_that_its_lease_was_taken_away`.
Same day: the manager declared a boot feature failed when its process was 0.5 s late and retried after 22 s; it
now waits. Status: fixed. Lesson: test that a loss is noticed, not only that the normal case renews.

### E-036 · ArduPilot reverses the steering when the boat backs up
Found 2026-12-24 (T-203, firmware source, then SITL). `PILOT_STEER_TYPE 0` (the default, and our setting) flips
the steering whenever the throttle is negative: a heading hold would turn the wrong way each time it backs up.
Fix: 3 in the link baseline, set by `control_switch`, and the script refuses the Jetson without it. Status: fixed.
Also found 2026-12-25 by the feature-integration chat (T-414) on SITL with numbers: sticks turn 1700 / throttle
1250 (turn right, astern) gave outputs 3-6 [1451, 1461, 1172, 1172], a left turn; with 3 [1090, 1172, 1461,
1461]. Since the merge of 2026-12-25 02:20 the vehicle mapping (console Vehicle view, Apply) is the only writer
of `PILOT_STEER_TYPE`; the link baseline and `control_switch` check it (one owner per setting, pitfall 17).

### E-035 · The boat moved when nobody should have been driving
Found 2026-12-24 (T-203; Apon's bench and SITL). (1) `RC3_TRIM 1064`, the bottom of the stick: the Jetson's stop
(1500) drove forward at 46 %. (2) ArduPilot gives the sticks back 0.5 s after the Jetson goes quiet, so the
throttle stick drove the boat with channel 6 on the Jetson side. Fix: trim 1500 (the probe FAILs otherwise,
`vehicle.yaml` refuses it); `control_switch.lua`. Status: fixed. Recheck the trim after every radio calibration.

### E-034 · The console could not start inside sim.launch.py or boat.launch.py
Found 2026-12-24 (feature-integration chat) launching the sim stack with its console for the Hold
view: `invalid literal for int() with base 10: '/dev/asv/vn200'`; the launch died and left the
nodes it had started (pitfall 35). The sensor launch files declare `port` and `params`;
`IncludeLaunchDescription` does not scope launch configurations, so after the sensors' include
the console's `port` was the VN-200's serial device (and its `params` would have been another
node's file). `sim_e2e.py` runs with `console:=false` and the console was always started alone, so
nothing caught it. Fix: `boat.launch.py` and `sim.launch.py` wrap each include in
`GroupAction(scoped=True)`. Status: fixed (branch `feat/F-01-hold-heading-lock`). Lesson: an
umbrella launch file scopes every include; run it once with every optional part on.

### E-033 · Transits ran 20-30 % faster than commanded: two drag models in one controller
Found 2026-12-24 (feature-integration chat) while measuring the hold's return speed (1.1 m/s against
a 0.8 m/s limit). The feed-forward used linear + quadratic drag; the disturbance observer and the
wave filter's motion model linear only. The observer took the quadratic drag for an outside push
(~38 N at 1 m/s) and the controller paid it twice: 0.8 -> 0.97 m/s, 1.2 -> 1.58 m/s. The hull model
in the closed loop had the same numbers, so every earlier test passed; the path guidance never
corrects along-track speed (its reference is the boat's projection), so nothing showed it. A first
fix (observer only) made it 10 % slow: the wave filter then believed the boat accelerated at
cruise. Fix: (D + Dq|v|) v in all three, on the wave-filtered velocity; regression test with a
hull 0.6x / 1.5x draggier and 25 % weaker than the controller believes: 0.80 and 1.18-1.19 m/s.
Heading-lock study rerun (`tools/studies/heading_lock/README.md`): same conclusions, the lock's
benefit under re-planning larger. Status: fixed (branch `feat/F-01-hold-heading-lock`). Lesson: one
physical model per controller, used by every block that predicts; test the speed you command,
not only the path you follow.

### E-039 · Horizon exposure helper can send an exposure window past the sensor edge
2026-12-25 (T-102). Stub reserving the ID; full entry follows on `feat/T-102-camera-solid`.

## 11. Known pitfalls

Learned by us or seen in other teams' code. Check new work against this list.

1. Holding on raw GNSS coordinates: the boat wanders with GNSS error and jumps when it jumps (C-008).
2. Fighting every wave: thrust doubles and saturates without holding better (C-008).
3. Magnetometer or INS heading on a slow boat near thrusters (D-004).
4. UM982 heading outside NARROW_INT, or with a wrong baseline length (C-005).
5. Arrival-time stamps: biased by latency and load; stamp at measurement time (D-008, conventions section 5).
6. DepthAI's default ROS time conversion happens once at start: after chrony steps the clock,
   every image stamp is off (fixed by converting on every frame, OAK doc).
7. Whole-frame auto-exposure darkens the water under a bright sky (horizon AE, D-009).
8. Generic component containers do not survive a respawn (E-002).
9. Pre-surveyed course coordinates: the course is assigned late (D-005).
10. DDS discovery over Wi-Fi (D-016).
11. An RC receiver that keeps sending frames after the link is lost hides the failsafe (C-002, T-207).
12. Pixhawk parameters drifting between sessions (C-007 `param_guard`).
13. Tuning against guessed hull numbers as if they were measured (C-007 tagged values).
14. A second publisher of the same TF (driver and URDF both): the URDF owns sensor frames.
15. Testing device code as root: root bypasses tty exclusive mode and file permissions, so
    permission bugs only show on the boat (E-012). Run hardware-facing tests as a normal user.
16. A simulator more permissive than the device (E-013): model what the device refuses.
17. A second master of receiver-wide settings: ArduPilot's GPS auto-config rewrites the UM982's
    mode and saves its config every 15 s (C-015). One owner per setting.
18. USB-serial bridges without a serial number (CH340): a vendor:product udev rule claims every
    such adapter; name them by USB port path (`setup_um982_host.sh`).
19. A control path from shore during an autonomous run (handbook 5.3), including a software
    abort over Wi-Fi: competition mode refuses every console operation while autonomous (C-017).
20. Exposing the ROS graph to the Wi-Fi (rosbridge, DDS): anything on the network can publish
    to an actuator topic. The console offers an allowlist of operations, checked on the boat.
21. Short node names in configs: a node in a namespace is `/<ns>/<name>` (`/vn200/vn200`), not
    `/vn200`. Anything that looks nodes up by name (console registry, parameter clients) uses
    the full name; check it with `ros2 node list` or against the launch file (E-019).
22. RC overrides with no RC receiver ever seen: after `RC_OVERRIDE_TIME` the channel KEEPS the
    last override value (ArduPilot `RC_Channel::update`). The timeout only hands control back
    if a receiver exists. Never run thrusters without a bound receiver + throttle failsafe.
23. `RC_OVERRIDE_TIME 0` disables overrides; `-1` never times out. ArduPilot drops overrides
    from any system other than `MAV_GCS_SYSID` silently (MAVROS defaults to system 1).
24. A parameter/mission/FTP download slows every stream on that MAVLink port 4x (E-020).
25. A MAVROS UDP endpoint without a fixed peer follows the last sender: a stray packet to the
    Jetson's :14550 would steer the overrides away. MAVROS binds to the boat address only.
26. ArduPilot 4.7 renamed `SYSID_THISMAV`, `SYSID_MYGCS`, `SRn_` (-> `MAV_SYSID`,
    `MAV_GCS_SYSID`, `MAV(n+1)_`); scripts must pick names by firmware version.
27. MAVROS aborts (not warns) without the GeographicLib geoid; and naming the MAVROS node in
    a launch file renames every node in its process.
28. Rebuilding UI controls on every data update: a click whose press and release land on
    different copies of a button is lost (E-023). Build controls once, update text in place.
29. A subscription in a reentrant callback group under a multi-threaded executor: two messages
    of the same topic can be handled at once and finish out of order (E-028). Anything that
    needs order (video packets, a filter's input) gets its own mutually exclusive group.
30. `ffmpeg -analyzeduration 0` does not mean "no analysis": 0 is "use the default" (5 s).
31. Large images (raw camera frames) over DDS with default buffers: most frames silently lost
    (E-025). And a Cyclone `SocketReceiveBufferSize min=` above the OS limit stops every node
    from starting; set `max` only (D-021).
32. Bench shortcuts left in the Pixhawk: on 2026-11-29 (bench, no receiver/power module) a
    chat walked through `FS_THR_ENABLE 0`, `BRD_SAFETY_DEFLT 0` and a `BATT_MONITOR` change to
    arm without them (whether all were applied: check with `pixhawk_probe`). With
    `FS_THR_ENABLE 0` and no receiver, thrusters keep the last override if the Jetson dies
    (teleop chat, SITL). Restore failsafes before any water run (section 13; T-201 baseline).
33. Ending a chat with work only in its sandbox (E-029): push, or leave a patch in the Project.
34. Two programs on one serial/USB tty (QGC, a terminal, MAVROS, the probe) split the bytes
    silently: both see broken packets. Only `pixhawk_relay` opens the Pixhawk port; the probe
    goes through MAVROS's tools endpoint (C-020). MAVROS on a tty alone retries only every
    30 s after an unplug or Pixhawk reboot (E-030).
35. Killing `ros2 launch` started in the background with `pkill -f "ros2 launch"` leaves its nodes
    running (they are its children, not its process group): in the sandbox three sim stacks ran at
    once, load 23 on 2 cores, controller at 20 Hz instead of 50, and tests failed for no code
    reason. Start launches with `start_new_session` and kill the group (as `sim_e2e.py` does), or
    `pkill -f /home/claude/asv/install/` before a run; check `uptime` when timings look wrong.
36. An included launch file's arguments stay visible to the includes after it unless the include
    is scoped (E-034): two files that both use `port` or `params` break each other silently.
    Umbrella files wrap each include in `GroupAction(scoped=True)`.
37. Rover's `PILOT_STEER_TYPE 0` reverses the turn while the throttle is negative, RC overrides
    included (E-036); the vehicle mapping sets 3.
38. ArduPilot's motor test: a disarm (the arm switch) does NOT stop it; a second test sent while
    one runs leaves the first motor running; it starts on an armed vehicle. Stop = the same command
    with timeout 0; one test at a time on your own clock [SITL, docs/sensors/pixhawk.md 18].
39. Rover's RC roles: steering = `RCMAP_ROLL`, throttle = `RCMAP_THROTTLE`, sideways =
    `RCMAP_YAW`. `RCn_REVERSED` reverses the Jetson's overrides too; switches reverse only with
    `RC_OPTIONS` bit 7, and Lua's `rc:get_pwm` ignores it: reverse switches on the transmitter.
40. With `RCn_OPTION 46` and no receiver ever seen, ArduPilot refuses every override (the switch
    reads LOW at boot) [SITL].
41. In MANUAL an OmniX boat counts as skid steering: |steering| + |throttle| > 1 scales both down
    before the mix (not lateral). The gate's allocation must expect it (T-203).
42. A fixed side rail without overflow: views below the window cannot be reached (E-040). Check a
    page at a laptop's real size (125-150 % scaling, ~1280x600 CSS px), not only desktop and phone.

---

## 12. Open questions

| ID | Question | Why it matters | Owner | Needed by | Status |
| --- | --- | --- | --- | --- | --- |
| Q-001 | 2027 venue and water: wave height and period, current | DP targets, wave-filter presets | Apon / organisers | Phase 4 | open |
| Q-002 | Final 2027 handbook | Task rules, light, reporting | organisers | Phase 6 | open |
| Q-003 | Reporting protocol spec (RoboCommand) | `asv_comms` reporter | organisers | Phase 7 | open |
| Q-004 | Task 5: slip-selection rule ("lowest number" / colour) and what counts as docked | `Dock` skill | Apon / handbook | Phase 6 | open |
| Q-005 | Is RTK (own base or NTRIP) allowed and practical at the venue? | Absolute error 1.1-1.4 m vs centimetres | Apon | Phase 3 | open |
| Q-006 | Hull mass, beam, thruster positions | Model, allocation, URDF | Apon (measure) | Phase 1-4 | open |
| Q-007 | VN-200 over USB or UART; does it have its own GNSS antenna? | Driver config, cross-check | Apon | Phase 1 | resolved 2026-11-28: USB, own GNSS antenna |
| Q-008 | OAK-D LR USB or PoE variant | Host setup, power | Apon | Phase 1 | resolved 2026-11-28: used over USB (SUPER_PLUS) |
| Q-009 | Which upgrades from the Components chat to adopt | Purchases | Apon | before Phase 2 | open |
| Q-010 | Repository license (package.xml says TBD) | Publishing | Apon | before publishing | open |
| Q-011 | GitHub URL of the repo; connect GitHub to Claude | Agents work on the real repo | Apon | now | resolved 2026-11-27: <https://github.com/arkoacharya/asv>, connected |
| Q-012 | Check section 15's "existing packages" against the real tree; is there already a `CLAUDE.md`? | Accurate repo map | agent | T-003 | resolved 2026-11-27: map checked against the uploaded repo; no earlier `CLAUDE.md` |
| Q-013 | Tracker frame: `map` (architecture) or `odom` (smooth through GNSS jumps) | Tracker design | design (Phase 5) | Phase 5 | open |
| Q-014 | RC link: confirm ExpressLRS receiver and protocol to the Pixhawk | Failsafe behaviour (C-002) | Apon | Phase 2 | answered 2026-12-24: FlySky FS-i6 with an i-BUS receiver, on RC IN by the parameter file of 2026-12-12; channels reach the Pixhawk (manual driving works); history: 2026-12-10: receiver bound, Pixhawk sees chancount 0 (likely CRSF on RC IN: needs the receiver model and port); 2026-11-29 an iBUS receiver was discussed (RC IN or TELEM3 `SERIAL5_PROTOCOL 23`) |
| Q-015 | UM982 board: firmware/authorization, USB bridge chip (serial number?), which receiver port the USB-C is, factory CONFIG | udev rule, rates allowed, owned settings | Apon (Jetson commands) | T-103 step 1 |resolved 2026-11-29: R4.10Build25623, HRPT00-S10C-P, FTDI FT230X with serial, USB-C = COM1, factory CONFIG in `docs/sensors/um982.md` |
| Q-016 | PPS: which Jetson header pin, overlay mechanism on JetPack 7.2.1 | chrony PPS (D-019) | Apon + agent | T-103 step 5 | resolved 2026-11-29: header pin 7 (PAC.06) via `setup_um982_pps.sh` (extlinux entry + overlay); hardware check pending |
| Q-017 | UM982 antennas: model, mounting positions, baseline (tape) | heading quality, extrinsics, C-005 check | Apon | T-103 step 3-4 | open; 2026-12-13 ranking (UM982 chat): two identical Waveshare "GPS External Antenna (E)" (L1/L2/L5, 45 mA, IP67) > two u-blox ANN-MB-00 (L1+L2) > Bingfu multi-band; each on a 10-15 cm metal plate; check the ELT0213 antenna supply limit (~100 mA: per port or total) |
| Q-018 | Power the UM982 from the boat 5 V (J1 pin 12) with a USB cable without power | receiver and Pixhawk GPS survive Jetson reboots | Apon | Phase 2 | open |
| Q-019 | depthai-ros v3 on the Jetson: exact runtime names (`r_set_auto_exposure_limit` vs `r_set_autoexposure_limit`), stop/start service names | console camera panels and restart | Apon (Jetson: `ros2 param list /oak`, `ros2 service list`) | T-112 bring-up | resolved 2026-11-30: `r_set_auto_exposure_limit`; services `stop_driver`/`start_driver`; no runtime brightness/contrast/saturation; `r_whitebalance` only with manual WB at start (E-022) |
| Q-020 | Does handbook 5.3 allow a watch-only telemetry link (boat to shore) during runs? | Whether the console may stay connected in competition (it already sends nothing to the boat while autonomous) | Apon / organisers (Discord) | Phase 7 | open |
| Q-021 | One Jetson RJ45 for Pixhawk + Mid-360: small Ethernet switch on the boat, or a USB 3 Ethernet adapter for one of them? | Wiring, a single point of failure, power | Apon + agent | T-104 | open |
| Q-022 | Pixhawk facts: V6X v1 or v2, firmware now on it, Ethernet adapter cable in hand, RC receiver bound to the Pixhawk (and which port/protocol, Q-014) | Firmware target, bench steps 1-4, override timeout check | Apon | T-105 bench | partly answered 2026-11-30 (Apon): "V6X" (v1 assumed, the probe's board id confirms: 53 = v1, 7001 = v2), "latest firmware, I believe" (ArduPilot or PX4 and version: probe step 1), Ethernet cable to the Jetson in hand, receiver bound | Update 2026-12-10 (Pixhawk chat, bench): CUAV V6X v1 (board id 53), ArduPilot 4.7.3; probe step 2 PASS over USB; Ethernet link not detected (Q-026); RC chancount 0 (Q-014); USB power only |
| Q-023 | Adopt the 2027 plan of `claude/finals-strategy.md` (T1 core+advanced, T5 core, T3 core+fire with a pump, T2 core; Bank/Build/Max runs)? Pump budget? | Which features are P0; whether the pump (C-17) is built | Apon | before 14 Jan 2027 | open |
| Q-024 | The `teleop_web` bench tool (2026-11-28 chat: browser joystick -> pymavlink RC overrides, SITL-tested) is not in the repo. Import it as a bench-only tool under `tools/`? It writes overrides directly, bypassing the actuator gate, and needs the Jetson's GCS id (245) to be accepted (D-020) | Manual driving before the gate exists vs one override writer | Apon | before T-208 | open |
| Q-025 | The synthetic-data kit (render_sprites.py, composite.py, ...; 2026-12-19/20 chat, delivered as zips) is not in the repo: add it under `tools/synthetic_data/` (Apon uploads the zip, or a chat re-exports it)? | F-18 reproducible, versioned with the class list | Apon | Phase 5 | open |
| Q-026 | Pixhawk Ethernet: `Link detected: no` with the home-made JST-GH-to-RJ45 cable while the Jetson jack works with a router cable: pinout (TX+/TX-/RX+/RX-) or a wire? Continue on USB (`link:=usb`) or TELEM2 serial meanwhile | D-020 transport | Apon (multimeter) | T-105 bench | open; meanwhile USB is the link (C-020, 2026-12-21), so this no longer blocks T-105 |
| Q-027 | Heading lock on short legs: the 10 s now count from when the boat has settled after the turn, so after a 90 deg corner at 0.8 m/s a leg needs about 14 m to lock (a 12 m square locks only its first leg). Count from the end of the turn instead (a 12 m leg would lock for ~9 s)? | F-41 behaviour on Task 1-2 legs | Apon | before course tests | open; current rule kept (D-025) |
| Q-029 | The thrusters' PWM range (`thruster_pwm` is a GUESS of 1100/1500/1900, the Blue Robotics Basic ESC range if those are the ESCs) and the mode channel: `MODE_CH 8` on a 6-channel FS-i6 reads a constant 1500 over i-BUS (mode slot 4). Keep 8, or none (0) and let control_switch.lua own the modes? | the vehicle mapping's GUESS values | Apon | before water tests | open |
| Q-028 | Manual hold control besides the terminal: a transmitter switch (FS-i6 channel 6) for "hold here" / auto-hold on-off, and/or a console control? Both are motion commands: the console has none by design (C-017), and the switch needs the RC channels (Q-014) and the gate (T-203) | how the pilot or operator selects station keeping by hand on the boat | Apon | before water tests of T-412 | answered 2026-12-24 (Apon): console buttons (C-022, T-413; Hold view); missions will say which hold features they use; `task hold` and `task auto-hold` stay |

---

## 13. Pending hardware checks

Each item is a step with an exit check in the device's integration doc.

- **Vehicle view on the boat (T-414)**, console README "Vehicle setup": MAVROS running, the probe
  not; Take control, Vehicle (key `-`), Read Pixhawk; Apply with thruster power OFF (writes what
  differs; reboots; reads back); the gate IDLE (channel 6 low); thrusters powered, props
  clear, *Thrusters clear*; Spin each (10 %, 2 s) and answer; if any was wrong: Put the fix in the
  editor, Apply (power off), spin all four again. Sticks: wiggle each (right / up must read +;
  else Reversed or Detect); switches show PILOT/JETSON and ARM/DISARM (reverse a backwards switch
  on the FS-i6); Apply after any change. Exit check: all four thrusters ✓ and `pixhawk_probe`
  says *vehicle mapping PASS*. The arm switch does not stop a motor test: keep the e-stop in reach.

- **Hand-push test of the console hold (T-413)**, in this order (console README table): (1) the
  strict channel 6 switch passes its bench tests (thrusters off, `/mavros/rc/out` outputs 3-6:
  LOW + armed + throttle up -> they move; HIGH -> 1500 whatever the sticks do; LOW again -> 1500
  until the throttle is centred; transmitter off -> `practice_mode.py status` says PILOT side);
  (2) the Vehicle view: all four thrusters spin-checked ✓ (T-414, above), `RC3_TRIM` 1500; (3) the
  actuator gate (T-203); (4) `/odometry/local` from
  the VN-200 and UM982 (feature 1); (5) shadow, thruster power off: `boat.launch.py profile:=bench`,
  Hold here, push the hull by hand: the Hold view shows the distance, margin events, the
  controller's estimated push and inputs, and SHADOW; (6) live in the water with the transmitter
  in hand, pushing on the hull away from the thrusters.
- **Competition mode on the Pixhawk before an event run** (from the "ASV ROS 2 feature plan"
  chat): `control_switch.lua` in practice mode (`SCR_USER1 1`) lets the Jetson drive with no
  transmitter heard; `python3 ~/practice_mode.py off` locks the boat when the transmitter is off
  (handbook 5.3). FlySky failsafe presets: channels 1, 3, 4 centred, 5 and 6 low. The script and
  `practice_mode.py` exist only on the Jetson and in that chat: bring them into the repo.

- **Restore the Pixhawk failsafes before any water run** (pitfall 32): `FS_THR_ENABLE` back on
  with a bound receiver, `BRD_SAFETY_DEFLT` and `BATT_MONITOR` to the T-201 baseline; check with
  `pixhawk_probe` (step 2) and a transmitter-off test (T-207).
- **Actuator gate on the Jetson (T-203)**: engage, `nudge --surge` and takeover PASS 2026-12-25; still to do: `--sway`,
  `--yaw` against the hull (T-208). To repeat from scratch, thruster power off first: `sudo apt install ros-jazzy-mavros
  ros-jazzy-mavros-msgs ros-jazzy-mavros-extras ros-jazzy-libmavconn` (together, so the versions match); coming from
  `main`, first `rm -rf build/asv_{control,guidance,sim} install/asv_{control,guidance,sim}`: these packages changed from
  C++ to Python and the old folders make the build fail ("File exists", rehearsed 2026-12-25); build, `ros2 run pixhawk_tools control_switch competition` (new script), `ros2 launch asv_bringup gate.launch.py`,
  `ros2 run asv_control gate status`; channel 6 low -> high must give ENGAGED; `gate nudge --surge 0.15`, `--sway`,
  `--yaw`; takeover during a nudge. Then the same with thrusters in water to check the corners (T-208).
- **FlySky failsafe presets (T-207):** channels 1, 3, 4 centred, 5 and 6 low; transmitter off while the Jetson drives
  must stop the thrusters (handbook 5.3). Not done as of 2026-12-24.
- **Auto-hold on the boat (T-412)**, once the gate (T-203) publishes `/control/autonomy_engaged`:
  `enabled: true` in `config/boat/control.yaml`; on the bench with thruster power off check that a
  transmitter takeover makes auto-hold `not_engaged` at once and that it never re-takes the boat
  until engaged again; then shadow mode on the water, margin events against a real shove.
- **Hold and heading lock on the Jetson (D-023), after merging `feat/F-01-hold-heading-lock`:**
  `colcon build`, then `ros2 launch asv_bringup sim.launch.py console:=false` and
  `python3 src/asv_bringup/test/sim_e2e.py` on the Jetson; record `/control/command` stamps for
  5 min of `task hold`: period jitter < 5 ms at 99.9 %, CPU of `/control/dp_controller` < 30 % of
  a core. If it fails, the core moves to C++ (D-023).
- **Feature manager on the Jetson** (`src/asv_system/README.md`, bring-up 1-5): demo features
  IDLE -> ACTIVE under `features hold` -> IDLE after; drivers started from their launch files
  show ACTIVE in `features status`; measure activation time of a configured feature.
- **Console after the recovery (T-007):** `git pull`, rebuild asv_console + asv_bringup, restart,
  Ctrl+Shift+R: camera view in the H.265 boat mode without a decoder node (E-027), a 30 s video
  plays (E-028), Record panel shows only length + label + Record video; needs the full ffmpeg
  (`scripts/setup_ffmpeg_host.sh --fix`, E-026).
- **Pixhawk Ethernet cable** (Q-026) and **RC input** (Q-014) before T-105 bench steps 3-7.
- **VN-200** (`docs/sensors/vn200.md`): host setup (USB, latency timer 1); probe PASS with
  roll/pitch sign checks and `mag-hdg` following `hdg` through a full turn, `|B|` 25-65 uT;
  ROS topics at rate incl. `/vn200/mag` 50 Hz; 2-min bench bag; mount near CG away from
  thruster cables, extrinsics measured; INS TRACKING outdoors; gravity angle < 2 deg in waves;
  10-minute log as first replay fixture; heading study thrusters off/on (T-111).
- **OAK-D LR** (`docs/sensors/oak_d_lr.md`): USB 3 at 5000 Mbit/s; probe PASS
  incl. depth accuracy at 3 m and 8 m; aligned depth really 1280x800; colour 30 + stereo 15 fps
  fit; exposure region works in sensor pixels; USB or PoE (Q-008); unplug recovery ~20 s;
  chip < 85 C after 30 min in sun; 10-minute log.
- **Raw frames + viewer MP4 (T-110, D-021):** on the Jetson `sudo ./scripts/setup_dds_host.sh`,
  new terminal, `ros2 daemon stop`; `oak.launch.py rgb:=raw viewer:=true`: viewer top line
  colour ~30 Hz and no yellow note; record 1 min MP4: frames ~1800, dropped 0 (if drops:
  `video_threads` 6, or `video_exact_colour` false), `htop` CPU while recording; extract frames.
- **VN-200 roll sign:** not verified on the bench (Apon skipped the recheck 2026-11-29; one run
  showed roll negative for what was meant to be +Y down). Check when mounted: lower the
  starboard side, `/attitude_tf/roll_pitch` x must go positive.
- **Note for T-302:** with INS not tracking (mode 0) the unit reports roll/pitch sigma 180/90
  deg, so `/vn200/imu` roll/pitch covariance is huge although the AHRS roll/pitch are good
  (gravity check 0.13 deg). Fine for `attitude_tf` (uses orientation only); an EKF fusing
  roll/pitch would ignore them until the INS tracks. Decide when configuring the EKFs.
- **VN-200 magnetometer calibration:** unit has no hard/soft-iron correction active
  (2026-11-29). After mounting: full slow turns on the water (or on the stand), fit HSI from
  `/vn200/mag_uncompensated`, check |B| constant within ~5 %. Needed before T-111.
- **Jetson udev leftovers:** moved aside 2026-11-29, `/dev/ttyUSB0` now `crw-rw----` (done);
  recheck before T-103 that no rule claims the UM982's adapter.
- **UM982** (`docs/sensors/um982.md` steps 1-8): host setup (`/dev/asv/um982`, no conflicting
  udev rule); probe `--query` (firmware, port) and indoor PASS; outdoors on a stand: NARROW_INT,
  baseline within 5 cm, heading direction/turn/pitch-sign/cover checks; extrinsics measured,
  ROS topics at rate, heading valid; chrony GNSS (SHM) then PPS `*` (pin 7 overlay: install and
  overlay verified 2026-11-29 (/dev/pps1); pulses need the wire + a fix; rerun `--verify` after
  every L4T update);
  static 30-minute log (GNSS wander for the study); probe rate 10.0 Hz with a fix (indoors
  without satellites it read 9.6 Hz with 0 missing epochs: receiver pacing, 2026-11-29); heading study recordings (T-111); second
  port feeding the Pixhawk with `GPS_AUTO_CONFIG 0` (C-015).
- **Mid-360:** upside-down mount appears upright in RViz; time sync; Ethernet setup.
- **Pixhawk over USB** (`docs/sensors/pixhawk.md` U0-U6, C-020; U0-U4 PASS 2026-12-24, left:
  U6 10 min, U5 again once the Pixhawk has its own 5 V): `--check` names
  `/dev/asv/pixhawk`; probe direct PASS (incl. `SERIAL0_PROTOCOL 2`); MAVROS launch shows the
  relay `UP`, `/pixhawk/status` STREAMING; probe beside MAVROS through the endpoint PASS; cable
  pulled 5 s and a Pixhawk reboot each recover in < 10 s without restarting MAVROS; 10 min with
  0 loss; 5 V BEC/power module on a POWER port before the boat.
- **Pixhawk link over Ethernet** (`docs/sensors/pixhawk.md` steps 0-7, once Q-026 is fixed): sim launch on the Jetson STREAMING;
  firmware ArduRover 4.7.x (right target: Pixhawk6X for V6X v1, CUAV-V6X-v2 for v2);
  `setup_pixhawk_host.sh --install` (geoid needs internet); `pixhawk_probe --transport usb
  --apply-link-params --reboot` all params PASS; cable + `--check` (carrier, 100 Mb/s, MAVLink
  on :14550); probe over Ethernet: 0 loss, RTT p95 < 20 ms, override handshake PASS, timeout
  ~0.5 s with the receiver on; MAVROS + monitor STREAMING; unplug / Pixhawk reboot / MAVROS
  kill recover; 2-min bench bag.
- **Pixhawk / RC:** OmniX motor order and directions (Motor Test, T-208); override switch
  (RCx_OPTION=46); override timeout stops the boat; ELRS failsafe detected (T-207).
- **Hull:** mass, beam, thruster positions (Q-006).
- **Operator console** (`src/asv_console/README.md`, bring-up steps 2-7): page from the laptop
  and a phone; tiles live with the real sensors (imu ~200 Hz, gnss.fix 10 Hz in System -> inputs);
  camera view in H.265 mode (with a decoder) and in raw mode (falls back to `image_raw` within
  ~4 s, E-022), hover depth vs a tape-measured distance; camera profiles `bright_noon` ->
  `as_shipped` change the picture (white balance left alone unless manual at start); Restart
  camera (stop_driver/start_driver) brings the picture back; video 30 s in H.265 mode says
  *camera H.265, not re-encoded* and the `.mp4` plays (README step 8), in raw mode re-encodes
  (note the Jetson CPU); two browsers, lease freed 10 s
  after the controlling laptop closes; competition mode refuses a mission start without the
  executive (full run-lock check once T-701 exists).

---

## 14. Conventions

Full rules: `docs/conventions.md`. The ones most often needed:

- SI units and radians; ENU yaw; compass headings only at driver boundaries.
- Stamp at measurement time; ROS time everywhere; PPS-disciplined clock.
- Every input in a StreamCache with a max age; every parameter declared.
- Only `actuator_gate` writes `/mavros/rc/override`.
- ROS-free cores with unit tests; thin components; status ladder up to water-verified;
  only bench-verified nodes in the boat launch.
- Commit subjects start with the ID (`T-103: ...`); this file is updated in the same commit.

---

## 15. Repo map

Checked against the repo on 2026-11-27.

| Path | Package | Status | Phase | Notes |
| --- | --- | --- | --- | --- |
| `src/asv_interfaces` | `asv_interfaces` | implemented | 1 | `InertialStatus`, `CameraStatus`, `StreamStatus`, `GnssHeading`, `GnssStatus`, `AutopilotStatus` (T-105), `TaskStatus`, `MissionStatus`, action `RunMission` (C-017); v1 (T-008): `FeatureState(Array)`, `Health`, `SystemHealth`, `Event`, `Reference`, `ControlStatus`, `TrackedObject(Array)`, srv `AcquireFeatures`, `RenewLease`, `ReleaseFeatures` |
| `src/asv_description` | `asv_description` | implemented | 1 | `asv.urdf.xacro` + `oak_d_lr.urdf.xacro`; mounting from `extrinsics.yaml` (`measured: false`); `gnss_main`/`gnss_aux` when present |
| `src/asv_bringup` | `asv_bringup` | implemented | 1 | `vn200.launch.py`, `oak.launch.py`, `um982.launch.py`, `mavros.launch.py`, `sensors.launch.py` (`pixhawk:=true`), `console.launch.py`, `system.launch.py`, `boat.launch.py`, `sim.launch.py`, `config/features.yaml` (feature registry, D-022), `config/boat/extrinsics.yaml`, `config/boat/{ardupilot_link,mavros,pixhawk}.yaml`, `config/boat/vehicle.yaml` (vehicle mapping design default, T-414), `config/missions/` (7 mission files), `config/course/sim_lake.yaml`, `config/cyclonedds.xml` (D-021), udev rules |
| `src/asv_drivers/vn200_driver` | `vn200_driver` | sim-verified (Jetson bring-up in progress) | 1 | 46 tests + sim integration PASS (incl. magnetometer, port detection, non-root); probe PASS on the real unit |
| `src/asv_drivers/attitude_tf` | `attitude_tf` | sim-verified | 1 | 4 tests |
| `src/asv_drivers/component_runner` | `component_runner` | sim-verified | 1 | E-002 |
| `src/asv_drivers/oak_tools` | `oak_tools` | sim-verified | 1 | 39 tests + sim integration PASS |
| `src/asv_common` | `asv_common` | implemented | 0 | 106 tests; `vehicle` (the vehicle mapping model, T-414, D-028; the OmniX table) |
| `src/asv_drivers/um982_driver` | `um982_driver` | sim-verified | 1 | 46 tests + sim integration 10/10 PASS (non-root); probe, simulator, bag report; bench next (T-103) |
| `src/asv_drivers/pixhawk_tools` | `pixhawk_tools` | USB probe bench-verified; USB relay sim-verified | 1-2 | 51 tests (23 core, 15 probe vs simulator, 5 relay, 3 devices, 5 vehicle link); `control_switch.lua` + installer `control_switch` (T-203); probe (+ read-only vehicle mapping check), relay (USB link, C-020), monitor (takeover channel from the vehicle mapping), simulator (motor test, outputs from the model), `autopilot.py` (the Vehicle view's link, T-414), `test/sitl_vehicle.py`; USB steps U0-U6 next (T-105) |
| `src/asv_drivers/safety_mcu_bridge` | `safety_mcu_bridge` | skeleton | 1-2 | T-106 |
| `src/asv_localization` | `asv_localization` | skeleton | 3 | |
| `src/asv_perception` | `asv_perception` | skeleton | 5 | |
| `src/asv_world_model` | `asv_world_model` | skeleton | 5 | |
| `src/asv_control` | `asv_control` | sim-verified (DP controller); actuator gate T-203 firmware-in-the-loop verified and run on the real Pixhawk (bench) | 2, 4 | Python (D-023); `core/dp.py`, `core/omnix.py` (C-021), `/control/dp_controller`; `core/gate.py`, `/control/actuator_gate`, `gate` CLI (T-203; channels, reversal and calibration from the vehicle mapping, T-414); 53 tests (dp 15, gate 38) |
| `src/asv_guidance` | `asv_guidance` | sim-verified (reference generator, auto-hold; same branch) | 4 | hold (margin) + path actions, heading lock F-41, auto-hold T-412, `task` CLI; 41 tests |
| `src/asv_planning` | `asv_planning` | skeleton | 6 | |
| `src/asv_safety` | `asv_safety` | skeleton | 2 | |
| `src/asv_skills` | `asv_skills` | skeleton | 6 | Python |
| `src/asv_mission` | `asv_mission` | skeleton | 7 | |
| `src/asv_comms` | `asv_comms` | skeleton | 7 | Python |
| `src/asv_sim` | `asv_sim` | implemented (same branch) | 1+ | 3-DOF OmniX hull in waves, closed loop (`Loop`, steppable; `simulate`), `/sim/boat`; 18 closed-loop tests |
| `src/asv_tools` | `asv_tools` | skeleton | 0+ | Python |
| `src/asv_viewer` | `asv_viewer` | implemented (sim) | 1+ | Python; browser viewer (C-013); timed MP4 / bag recording; DDS setup check |
| `src/asv_console` | `asv_console` | sim-verified | 1+ | Python + HTML/JS; operator console, port 8090 (C-017); 85 tests; own simulator `console_sim`; camera video recording, own H.265 decoder (E-027, E-028); Hold view (T-413, C-022: `core/hold.py`, `core/sim_hold.py`, `web/views/hold.js`); Vehicle view (T-414, D-028, C-023: `core/vehicle.py`, `core/sim_vehicle.py`, `web/views/vehicle.js`) |
| `src/asv_system` | `asv_system` | sim-verified | 0 | Python; feature registry + feature manager (leases), FeatureNode base, Health, EventLog, `features` CLI, demo features (D-022); 26 tests |

Other folders: `scripts/` (`install_ros2_jazzy.sh`, `setup_vn200_host.sh`, `record_vn200.sh`,
`setup_oak_host.sh`, `oak_probe.sh`, `setup_dds_host.sh`, `setup_um982_host.sh`, `setup_um982_time.sh`, `setup_um982_pps.sh`, `setup_pixhawk_host.sh`), `docs/sensors/` (`vn200.md`, `oak_d_lr.md`, `um982.md`, `pixhawk.md`), `tools/` (`check_repo.py`, `studies/`), `docs/`,
`docker/`, `firmware/safety_mcu/`, `models/`, `data/`, `.github/workflows/`.

---

## 16. Related documents

- Documentation index: `docs/README.md`. Features: `docs/architecture/FEATURES.md` (D-022).
- Strategy and planning (Project docs, mapped in `docs/strategy/README.md`): `handbook-analysis.md`,
  `mission-plan.md`, `mission-mastery-brainstorm.md`, `finals-strategy.md`,
  `feature-integration.md`, `synthetic-data.md`. Hold-Fast study: `tools/studies/holdfast/`.
- Architecture (live, claude.ai): <https://claude.ai/code/artifact/c3e9cd4c-beee-4148-a70a-d5ccae41f9ed>;
  snapshot in `docs/architecture/ARCHITECTURE.md`; PDF in the Project files
  (`ASV Software Architecture Tasks 1 2 3 5.pdf`).
- Integration docs: `docs/sensors/vn200.md`, `docs/sensors/oak_d_lr.md`, `docs/sensors/um982.md`, `docs/sensors/pixhawk.md` (same text as the claude.ai Project docs `claude/vn200-integration.md`, `claude/oak-d-lr-integration.md`, `claude/um982-integration.md`, `claude/pixhawk-integration.md`).
- Getting started (zero to first water run): `docs/GETTING_STARTED.md`.
- Repository: <https://github.com/arkoacharya/asv>.
- Operator console: `src/asv_console/README.md` (same text as the Project doc `claude/operator-console.md`); mission files `src/asv_bringup/config/missions/README.md`.
- This file's mirror (claude.ai Project doc): `claude/project-memory.md`.
- Rules: `docs/conventions.md`; package README template: `docs/templates/package_README.md`.
- Study: `tools/studies/dp_station_keeping/README.md`.
- Competition: RoboBoat 2026 Team Handbook (Project file); 2027 handbook pending (Q-002).
- Reviewed code: Team Inspiration RoboBoat 2025 repo; Team Inspiration `rx26_asv` (RobotX 2026).
