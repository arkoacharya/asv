# Conventions

Rules every package follows. The reasons are in `PROJECT_MEMORY.md` (decisions D-xxx, plan
changes C-xxx); change a rule here only together with a new entry there.

## 1. Repository layout (C-011)

```text
asv/
├── PROJECT_MEMORY.md        # plan, decisions, status, logs: read first, update last
├── CLAUDE.md                # instructions for AI agents working in this repo
├── docs/                    # architecture snapshot, conventions, templates, memory archive
├── scripts/                 # host setup (udev, chrony/PPS), probes, install helpers
├── tools/                   # repo checks and studies; not installed on the boat
├── firmware/                # code for microcontrollers (safety MCU)
├── models/  data/           # model manifests and dataset manifests (no large binaries)
├── docker/                  # CI and laptop image only; the Jetson runs ROS natively (C-010)
└── src/
    ├── asv_interfaces/      # every custom msg / srv / action
    ├── asv_description/     # URDF/xacro, meshes
    ├── asv_bringup/         # launch files, udev rules, config/{boat,course,day}/
    ├── asv_common/          # ROS-free helpers shared by all (C++ header-only + Python)
    ├── asv_system/          # feature manager, FeatureNode base, health, events (D-022)
    ├── asv_drivers/         # a FOLDER: one package per device (own deps, probe, simulator)
    │   ├── vn200_driver/  attitude_tf/  component_runner/  oak_tools/
    │   └── um982_driver/  safety_mcu_bridge/
    └── asv_<layer>/         # ONE package per layer; one subfolder per node inside it
        localization, perception, world_model, control, guidance, planning,
        safety, skills, mission, comms, viewer, console, sim, tools
```

A node with a heavy or hardware-specific dependency (TensorRT/CUDA, a vendor SDK, PCL) is its
own package next to its layer's (`asv_detector_trt`, `asv_lidar`), so the layer package and CI
build everywhere (P-07).

Why the two shapes: drivers have unrelated dependencies (serial, DepthAI, Livox SDK) and their
own probes and simulators, so each is a package; a layer's nodes share types and maths, so a
layer is one package and builds one core library.

Where things go:

| Thing | Place |
| --- | --- |
| Launch files | `asv_bringup/launch/` (one per subsystem + `boat.launch.py`, `sim.launch.py`) |
| Boat-specific numbers (mass, thrust, extrinsics, gains) | `asv_bringup/config/boat/` |
| Course-specific (geofence, start hint) | `asv_bringup/config/course/` |
| Day-specific (task queue, run length, report endpoint) | `asv_bringup/config/day/` |
| A node's default parameters | its package `config/` |
| New message, service or action | `asv_interfaces` (never in a feature package) |
| A new capability (feature) | a row in `asv_bringup/config/features.yaml` first (section 12) |

Every package has a `README.md` built from `docs/templates/package_README.md`.

## 2. Inside a package

C++ (`ament_cmake`):

```text
asv_control/
├── include/asv_control/       # headers of the core library
├── src/core/                  # ROS-free library <pkg>_core: maths, state machines, parsers
├── src/ros/                   # thin rclcpp components that wrap the core
├── test/                      # gtest on the core; launch_testing for node wiring
├── config/                    # default parameters
└── README.md
```

Python (`ament_python`): `<pkg>/core/` (no `rclpy` import allowed) and `<pkg>/ros/`.

**ROS-free cores (C-007).** Anything that can be wrong in an interesting way (a decoder, a
filter, a controller, a planner) lives in the core and is unit-tested without ROS. Nodes only
convert messages, read parameters and call the core. Nodes are components, so the same code
runs in one process (zero-copy) or split.

## 3. Status ladder and the boat launch

`planned -> skeleton -> implemented (unit tests) -> sim-verified -> bench-verified -> water-verified`

A package's README states its status; `PROJECT_MEMORY.md` section 15 mirrors it. **Proven-only
boat launch (C-007):** `boat.launch.py` includes only nodes that are bench-verified or better;
everything else runs only with `sim:=true` or in shadow mode.

**Shadow mode:** a new controller or skill first runs on the water with its outputs logged but
not sent (the actuator gate ignores it), and is compared with what the boat actually did.

## 4. Names

| Item | Rule | Example |
| --- | --- | --- |
| Package | `asv_<layer>`; drivers `<device>_driver` | `asv_control`, `um982_driver` |
| Node | snake_case, what it does | `gnss_frontend`, `actuator_gate` |
| Topic | `/<device>/...` for drivers, `/<layer>/...` otherwise | `/um982/fix`, `/control/status` |
| Frame | REP-105 + URDF names | `map`, `odom`, `base_footprint`, `base_link`, `vn200_link`, `oak_rgb_camera_optical_frame` |
| Parameter | snake_case; unit suffix when not SI-radian | `max_age_s`, `baseline_tolerance_m`, `fov_deg` |
| C++ namespace | `asv::<layer>`; core code in `asv::<layer>::core` | `asv::control::core::WaveFilter` |
| Task / decision IDs | from `PROJECT_MEMORY.md` | `T-103`, `D-012`, `C-008`, `E-004`, `Q-005` |

## 5. Units, frames, time

- SI units and **radians** inside the stack; degrees only in config files and logs for humans
  (parameter name ends in `_deg`).
- Yaw is **ENU** (0 = east, counter-clockwise, REP-103). Compass headings (true north,
  clockwise) exist only at the driver boundary; convert with `asv_common` angles.
- Body frames are FLU. Roll and pitch live only in `base_footprint -> base_link` (200 Hz from
  the VN-200), so estimation and control stay planar.
- **One datum, one projection:** latitude/longitude <-> metres only through
  `asv_common::LocalTangentPlane` with the datum from `/localization/datum`.
- **Stamp at measurement time**, never arrival: GNSS at the fix epoch, camera at mid-exposure,
  IMU from the device clock (lower envelope). The Jetson clock is disciplined by the UM982 PPS
  through chrony. Nodes use ROS time (sim time in replay and simulation), never wall time.
- The controller runs in `odom`; anything given in `map` enters control through the
  rate-limited setpoint bridge (C-008).

## 6. Parameters and configuration

- Every parameter is **declared** with a description and a range; undeclared parameters are
  an error. `asv_tools check_config` loads every config file and fails on unknown keys.
- **Tagged hull numbers (C-007):** physical numbers about the boat are written
  `{value: ..., source: MEASURED|TEAM|SPEC|GUESS, note: ...}` and loaded with
  `asv_common.tagged`; `check_config` lists every GUESS before a water run.
- ArduPilot parameters have a committed **baseline**; `param_guard` compares the Pixhawk
  against it before arming.

## 7. Inputs, QoS and health

- Every input is held in an `asv_common` **StreamCache** with a max age and read with
  `fresh(now)`; a stale input is an explicit case (degrade, stop, or report), never silently
  reused.
- QoS: sensor streams `SensorDataQoS` (best effort, keep last); commands and states reliable;
  datum, maps and static data transient-local.
- Every node publishes `/diagnostics`; drivers also publish a typed `/<device>/status`.

## 8. Actuators and safety

- **Only `actuator_gate` writes `/mavros/rc/override`.** Nothing else commands the thrusters,
  with one bench exception (C-023): the console Vehicle view's spin test, ArduPilot's own Motor
  Test for one thruster at low throttle, timed by the Pixhawk, on a disarmed boat in practice
  mode.
- **The vehicle mapping** (thruster outputs and directions, RC channels, frame) is set only in
  the console's Vehicle view (T-414, D-027): it writes `~/asv_data/vehicle/active.yaml` and the
  Pixhawk's parameters (read back). Code reads it through `asv_common.vehicle`; nothing else
  hard-codes a channel or an output number.
- The gate sends neutral on a stale command, a supervisor stop, a wrong ArduPilot mode or the
  override switch off (RCx_OPTION=46), and latches after an RC takeover until the operator
  re-enables autonomy: channel 6 from low to high, or the engage service (C-002).
- `control_switch.lua` on the Pixhawk decides who drives: channel 6 low = only the sticks, high =
  only the Jetson, motors stopped while the Jetson is silent (T-203).
- The hardware e-stop never depends on software.

## 9. Testing

Three layers, each required before the next phase (architecture: Testing):

1. **Unit tests** on cores (gtest / pytest), run by `colcon test` and CI.
2. **Replay**: recorded MCAP runs through the pipeline, outputs compared with labelled truth.
   Fixtures live in the package's `test/fixtures/` (small) or are fetched by manifest (large).
3. **Simulation** with referees that score runs automatically.

Every on-water failure becomes a replay or simulation regression test. Simulators of a device
live with its driver (`vn200_sim.py`, `fake_oak`, `um982_sim.py`).

## 10. Logging

An always-on MCAP recorder (zstd) runs on the boat from Phase 1. Every water run is kept with a
note in `PROJECT_MEMORY.md` (execution log) naming the bag and what it is good for.

## 11. Git

- Branches: `feat/T-103-um982-driver`, `fix/E-004-...`, `docs/...`.
- Commit subject starts with the task, error or decision ID: `T-103: decode UNIHEADINGA`.
- Never commit `build/`, `install/`, `log/`, TensorRT engines, raw datasets or bags.
- Agents commit only when asked, and end the message with their attribution lines.
- Every change of plan updates `PROJECT_MEMORY.md` in the same commit.
- **IDs are reserved by pushing.** Several chats work at once (E-029). Before using a new
  D-/C-/E-/Q-/T- number, pull, add the entry (even a one-line stub) to `PROJECT_MEMORY.md`
  and push that commit to `main`; a rejected push means someone else took numbers: pull and
  take the next. `tools/check_repo.py` warns when a fetched branch defines an ID differently.
- **Work that is not pushed does not exist.** A chat's sandbox disappears; at the end of every
  session either push (Apon asks for it) or leave a patch in the Project. Never end with
  "staged locally".

## 12. Features (D-022)

- Every capability is a **feature** in `asv_bringup/config/features.yaml`: plan ID, nodes,
  `requires`, status, resources. Planned features are listed before they are built.
- Feature nodes are **lifecycle nodes built on `asv_system` `FeatureNode`**: heavy setup in
  configure, inputs and timers only while active (`active_subscription`, `active_timer`),
  health on `/system/health`, decisions on `/system/events`. Design and contract:
  `docs/architecture/FEATURES.md`.
- `activation: on_demand` is the default. A feature runs only while a task holds a lease
  (`FeatureClient.use` / `use_skill`). `boot` is for drivers, safety, localization and the
  control core.
- A skill declares its `requires` / `optional` features in the registry's `skills:`; nothing
  else may activate features (no node calls another node's lifecycle services directly).
- The run profile decides what may be activated: `boat` = bench-verified or better (C-007),
  `bench`/`sim` = implemented or better.
