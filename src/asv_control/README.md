# asv_control

Wave-rejecting dynamic positioning: wave filter, disturbance observer, cascade controller, allocator.
Holds position and/or heading (F-01) and tracks the guidance reference on paths.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| **sim-verified** (`dp_controller`, `actuator_gate`) | 4 (gate: 2) | T-403..T-406, F-01; gate T-203 | Python (D-023) | Control |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Holds position and heading and follows paths in heavy waves, and recovers from a hand push
(C-008, study in `tools/studies/dp_station_keeping/`). Runs in the **odom** frame, so a GNSS
jump never kicks the boat (D-007). The maths is a ROS-free core (`asv_control/core/`) tested
without ROS; the node is thin. Feature `hold_fast` in the registry: it runs only while a task
holds a lease on it (D-022).

## Nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `core/dp.py` `WaveFilter` | core | LF/WF Kalman per axis [pL, vL, pW, vW]: SMOOTH rides the wave jiggle (sigma_LF 0.4), STIFF bypasses it |
| `core/dp.py` `DPController` | core | Position -> velocity -> force cascade (pull-back capped at 1.5 m), heading -> yaw rate -> moment, accelerometer disturbance observer (wc 0.8 rad/s) |
| `core/dp.py` `Allocator` | core | Wrench -> normalized surge/sway/yaw with \|s\|+\|w\|+\|y\| <= 1 so ArduPilot's OmniX mixer never rescales; heading first (yaw up to 0.6); slew limit |
| `core/omnix.py` | core | **The** OmniX table: corner -> ArduPilot motor number and signs, and our -> ArduPilot sign conversion (PLAN.md conflicts 2-3, C-021). The gate (T-203), simulators and setup panel use it |
| `ros/dp_controller_node.py` | lifecycle node `/control/dp_controller`, 50 Hz | Runs the chain on `/control/reference`; publishes command and status; `shadow` parameter |
| `core/gate.py` | core | Gate state machine, RC scaling, everything that ends autonomy (T-203) |
| `ros/actuator_gate_node.py` | boot feature `/control/actuator_gate`, 50 Hz | The only writer of `/mavros/rc/override` |
| `ros/gate_cli.py` | `ros2 run asv_control gate` | status, engage, disengage, nudge (one direction, at most 0.3 for 3 s) |
| wave estimator | (T-402, planned) | Wave peak frequency from the IMU spectrum |

## Interfaces

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/odometry/local` (`topics.odometry`) | nav_msgs/Odometry | odom-frame state; stale > 0.3 s (`odom_timeout_s`) -> FAILED and neutral |
| `/vn200/imu` (`topics.imu`) | sensor_msgs/Imu | acceleration for the observer, gravity removed with the IMU's own orientation; stale > 0.2 s -> DEGRADED, observer holds |
| `/control/reference` | asv_interfaces/Reference | from `asv_guidance`; stale > 0.5 s -> hold the last pose, unlocked |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/control/command` | asv_interfaces/ControlCommand | normalized surge/sway/yaw (FLU, CCW +), wrench, `shadow` flag; neutral on stop |
| `/control/status` | asv_interfaces/ControlStatus | errors, saturation, observer, heading lock, wave filter |

`Reference.position_mode` (HOLD / TRACK / FREE) and `heading_mode` (HOLD / LOCKED / FREE ...)
are independent: FREE on an axis means no thrust on it and no disturbance compensation there.

### Actuator gate (T-203)

| Topic | Type | Notes |
| --- | --- | --- |
| in `/control/command` | ControlCommand | fresh (< 0.2 s), finite, not `shadow`, from one source; otherwise neutral |
| in `/mavros/state`, `/mavros/rc/in` | mavros_msgs | armed, mode, takeover switch |
| in `/mavros/debug_value/named_value_float` | DebugValue `SWITCH` | who the Pixhawk lets drive (`control_switch.lua`); needs `mavros_extras` |
| in `/system/health/summary` | SystemHealth | mode STOP ends autonomy (T-204) |
| service `/control/actuator_gate/engage` | std_srvs/SetBool | operator |
| out `/mavros/rc/override` | OverrideRCIn | steering, throttle, sideways; everything else untouched; nothing while IDLE |
| out `/control/gate/status`, `/control/autonomy_engaged` | GateStatus, Bool | 10 Hz; true -> false makes the feature manager end every task that moves the boat |

| State | Sends | Leaves it when |
| --- | --- | --- |
| IDLE | nothing | channel 6 goes low -> high, or the service is called, and nothing forbids it |
| ENGAGING | neutral | the Pixhawk accepts the Jetson, mode MANUAL, armed, and nobody commands motion yet -> ENGAGED; 30 s -> IDLE |
| ENGAGED | the command, or neutral | channel 6 low, disarmed, mode change, HOLD > 1.5 s, link, RC data or switch script lost, supervisor STOP, a second writer of the override topic, operator -> IDLE |

IDLE is a latch: whatever ended it, nothing starts again until somebody engages.

## Parameters and config

- Gate: RC channels, stick reversal and calibration from the vehicle mapping (T-414, D-027): the file the
  console's Vehicle view applied (`~/asv_data/vehicle/active.yaml`), else the design default
  `config/boat/vehicle.yaml` (a warning says so); `vehicle_file` forces a file. A newly applied mapping is
  taken while IDLE, never under a driven boat (event `gate.vehicle`). Timeouts in `config/boat/control.yaml`.

- Every field of `core/dp.py` `Config` is a ROS parameter of the same name. Gains: `kp_pos 0.7,
  kv 1.8, kpsi 2.4, kr 5.0, dob_wc 0.8, wf_sig_lf 0.4` (heading gains raised from the C-008 study's
  1.5 / 4.0, D-025). Hull and thrust numbers are **GUESS** until system identification (T-401).
- `dob_frame: auto` (D-024). `shadow: true` in `config/boat/control.yaml`, `false` in `config/sim/`.

## Design decisions

**Two layers: a script on the Pixhawk and this gate (T-203).** Alternatives: the gate alone (a crashed or
frozen Jetson decides nothing, and ArduPilot then gives the sticks back after 0.5 s: the bench showed the
boat driving from the stick with the switch on the Jetson side); the script alone (cannot see who commands,
or whether a task is stale). Conclusion: the script decides *who* and stops the motors when the Jetson is
silent, the gate decides *what* and *when again*. Either one alone is enough to stop the boat.

**Moving channel 6 from low to high engages.** C-002 asked for a separate operator action after a takeover.
Alternative: only the service. That needs a laptop at every handover, at the start line too, and the
handbook forbids control traffic to the boat in autonomy. The switch is itself a deliberate act by the
person holding the boat, and the danger C-002 guards against, an old task resuming, is closed twice: the
feature manager ends every motion task at a takeover, and the gate does not engage while anyone still
commands. `engage_on_switch: false` gives the strict version.

**Steering in reverse.** ArduPilot's default (`PILOT_STEER_TYPE 0`) turns the steering round when the
throttle is negative, so the heading loop would push the wrong way whenever the hold backs up. Alternative:
flip the sign here; rejected, it breaks silently when the parameter changes. The parameter is set to 3 by
the vehicle mapping (console Vehicle view, Apply; the only writer since 2026-12-25), checked by the probe and
`control_switch`, and the script refuses the Jetson without it.

**The channels come from the vehicle mapping, not from a file of the gate's own.** The gate first read its
own `rc:` block in `config/boat/vehicle.yaml`; the console's Vehicle view (T-414) writes the mapping to the
Pixhawk and to `~/asv_data/vehicle/active.yaml`. Two copies are how the numbering got mixed up before (Apon:
"this panel must be the only place this mapping is set"). Alternatives: keep the gate's block and make the
panel write it too (two layouts for one fact, and the gate would read a file the panel had not yet applied to
the Pixhawk); read the Pixhawk's parameters at start (nodes have no parameter access, C-018). Chosen: the
applied file through `asv_common.vehicle.load_active()`, with the calibration the Pixhawk reported at Apply.
A reversed stick (`RCn_REVERSED`) is sent reversed (`Axis.reversed`): ArduPilot turns overrides round too.
`Axis.pwm` and the panel's `stick_pwm` are checked to give the same numbers (`test_gate.py`). Still open: refuse
to engage when the Pixhawk no longer matches the applied mapping (param_guard T-202).

**Nothing left in a queue may move the boat.** When MAVROS was killed while driving and restarted, it was
sometimes handed old overrides, and the thrusters ran again for 0.5 s although the gate had let go (seen on a
second, direct link to the firmware; Fast DDS, not seen with Cyclone DDS). Alternative: a best effort publisher;
MAVROS then does not connect at all. Two rules instead: the gate sends neutral 0.3 s after the Pixhawk's data
stops, and the script releases the motors after a silence only once it has seen neutral for 0.1 s. 8 kills, 4 with
each DDS: at rest every time.

**The dead zone is inverted.** RC values are computed as the exact inverse of ArduPilot's scaling, so a 2 %
command is not swallowed by the 30 us dead zone.

**Python, not C++ (D-023).** The skeleton was C++. Proposal: Python with numpy, like the rest of
the feature code. Alternative: C++ for real-time determinism. Robustness criteria: (1) one
implementation shared by the node, the closed-loop tests and the studies, so what is tested is
what runs; (2) 50 Hz needs ~100 us per step (measured here: controller 104 us, guidance 5 us on
x86; expect ~3-4x on the Orin Nano, still ~2 % of the 20 ms budget); (3) the risk is jitter (GC,
executor), not mean time. Conclusion: Python now; a Jetson timing check (period jitter < 5 ms at
99.9 %, section 13) decides whether the core moves to C++ later, behind the same interface.

**Separate position and heading holds (PLAN.md feature 4).** One controller with a mode per axis,
not two registry features: both would own `/control/dp_controller`, and the manager would stop it
for one while the other still needs it. FREE gives that axis zero thrust, so the other axis gets
the whole allocator budget.

**Disturbance observer frame (D-024).** Measured on the hull model, cross-track / position RMS:

| Observer frame | position-only hold, bow spinning 10 / 23 / 37 deg/s | 20 m square 0.8 / 1.5 m/s |
| --- | --- | --- |
| body (C-008) | 0.22 / 0.36 / 0.44 m | 0.12 / 0.27 m |
| world | 0.13 / 0.12 / 0.12 m | 0.14 / 0.37 m |
| **auto** (world only while the heading is free) | 0.13 / 0.12 / 0.13 m | 0.12 / 0.27 m |

Wind, current and wave drift keep their world direction when the hull turns (world wins); on a
path the estimate also carries hull-fixed model error, which turns with the hull (body wins).
Modelling that error away would need hull numbers we do not have, so `auto` uses each frame where
it measured better; at a fixed heading the frames are identical. A frame change rotates the
filter state, so the estimate does not jump.

**One drag model everywhere (E-033).** The feed-forward used linear + quadratic drag, the
disturbance observer and the wave filter's motion model linear only. The observer took quadratic
drag for an outside push and the feed-forward added it again: the boat ran 20-30 % fast
(0.8 -> 0.97 m/s, 1.2 -> 1.58 m/s). All three now use (D + Dq|v|) v, the observer and the wave
filter on the wave-filtered velocity. Measured: 0.80 and 1.18-1.19 m/s in calm water, current,
waves, and with the hull's drag 0.6x / 1.5x or its thrust -25 % against what the controller
believes (the observer absorbs the difference). Holds were unaffected (the boat barely moves).

**Heading-lock profile (D-025).** The lock gets the normal gains (`lock_*_scale 1.0`, `lock_ki 0`):
the study (`tools/studies/heading_lock/`) found that extra stiffness and an integral buy nothing
and the integral worsens the worst case. The lock's value is a frozen reference (guidance).

## Tests

- `test/test_dp.py` (15): allocator budget and priority, slew, wave filter, loops converge, observer
  removes a push and a yaw moment, pull-back cap, gravity removal, each free axis, observer frame,
  the OmniX table and one sign test per axis.
- `test/test_gate.py`: scaling against ArduPilot's own formula, signs, engaging, every reason that ends it, latch,
  no old task after a takeover.
- `asv_bringup/test/sitl_gate.py`: real Rover firmware + `control_switch.lua` + MAVROS + feature manager + gate (by hand).
- Closed loop with the hull and waves: `asv_sim/test/test_closed_loop.py` (incl. transit speed under hull mismatch). Through ROS and the
  feature manager: `asv_bringup/test/sim_e2e.py` (CI).

## Troubleshooting

| Symptom | Check |
| --- | --- |
| Health FAILED "no odometry" | `/odometry/local` publishing? In sim the boat simulator provides it |
| Thrusters never move on the boat | `ros2 run asv_control gate status` says why. The controller itself is in shadow (`config/boat/control.yaml`) until water tests: the gate sends neutral for it |
| Gate says "switch script is silent" | `ros-jazzy-mavros-extras` installed? `ros2 run pixhawk_tools control_switch status` (stop MAVROS first) |
| Gate waits for "X is already commanding" | stop that task; it is what prevents an old one from resuming |
| Boat holds an old pose after a skill ends | the reference went stale (> 0.5 s): the controller holds the last pose until the lease ends and it stops |
| Boat wanders 0.5 m right after a task starts | the observer starts from zero and needs ~3 s to learn the wind and current |
| Position hold poor while the bow spins | position-only hold in a strong yaw moment: check `dob_frame: auto` |

## Exit criteria

- [x] Sim: station keeping <= 0.3 m and <= 3 deg RMS in Hs 0.3 m; 40 N push recovered; square within 0.3 m (2026-12-24)
- [ ] Jetson timing check (D-023)
- [x] Gate: firmware in the loop, `asv_bringup/test/sitl_gate.py` (takeover with the stick at full reverse, gate and MAVROS killed while driving, disarm, practice mode; 2026-12-24)
- [ ] Gate on the bench: `gate nudge` on each axis with the thrusters (T-208), then takeover and a Jetson kill on the water
- [ ] Firmware in the loop: SITL with our hull over JSON, through the gate (PLAN.md feature 4)
- [ ] Shadow mode on water: output logged and sane while the gate sends nothing
- [ ] Phase 4 on water: the same targets in the roughest water available

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`; features: `docs/architecture/FEATURES.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (C-008, D-023..D-025, C-021, F-01)
