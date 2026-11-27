# asv_control

Wave-rejecting dynamic positioning: wave filter, disturbance observer, cascade controller, allocator, actuator gate.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 4 (actuator gate: 2) | T-203, T-402..T-406 | C++ | Control (real-time priority, pinned cores) |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Holds position and heading and follows paths in heavy waves, and recovers from a hand push
(C-008, study in `tools/studies/dp_station_keeping/`). Runs in the **odom** frame, so a GNSS
jump never kicks the boat. The maths lives in a ROS-free core library tested on synthetic
waves; the nodes are thin.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `wave_estimator` | core module + node (1 Hz) | Wave peak frequency from the VN-200 acceleration spectrum |
| `wave_filter` | core module | Model-based LF/WF Kalman filter per axis [pL, vL, pW, vW]; presets SMOOTH (sigma_LF 0.4) and STIFF (bypass) |
| `disturbance_observer` | core module | Accelerometer-based (acceleration feedback), 2nd-order low-pass, wc 0.8 rad/s |
| `dp_controller` | core module | Position -> velocity -> force cascade + heading -> yaw rate -> moment; reference feed-forward |
| `allocator` | core module | Body wrench -> ArduPilot OmniX throttle / lateral / steering inputs; heading priority; deadband compensation; slew limits; ArduPilot's mixer never saturates |
| `dp_control_node` | component, 50 Hz | Runs the chain; publishes command, status, observer state |
| `actuator_gate_node` | node, 50 Hz | The only writer of `/mavros/rc/override`: neutral on stale command, supervisor stop, wrong mode or override switch off; latch after RC takeover; shadow mode |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/odometry/local` | nav_msgs/Odometry | Odom-frame state |
| `/vn200/imu` | sensor_msgs/Imu | Acceleration for the DOB, spectrum for the wave estimator |
| `/control/reference` | asv_interfaces/Reference | From asv_guidance |
| `/safety/supervisor/mode` | asv_interfaces/SystemHealth | Gate input |
| `/mavros/state, /mavros/rc/in` | mavros_msgs | Mode, override switch (RCx_OPTION=46), RC takeover |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/control/status` | asv_interfaces/ControlStatus | Errors, saturation, mode |
| `/control/observer_state` | asv_interfaces/DPObserverState | LF pose/velocity, disturbance, wave frequency |
| `/control/channels` | asv_interfaces (TBD) | Normalized throttle / lateral / steering before the gate |
| `/mavros/rc/override` | mavros_msgs/OverrideRCIn | Actuator gate only, MANUAL mode |

## Parameters and config

- Gains start from the study (`kp_pos 0.7, kv 1.8, kpsi 1.5, kr 4.0, dob_wc 0.8, wf_sig_lf 0.4`),
  tuned on a GUESS model: retune after system identification (Phase 4).
- Boat model numbers (mass, added mass, drag, thrust) are tagged values (C-007).

## Exit criteria

- [ ] Phase 2 (gate): RC takeover and a Jetson kill both stop the boat on the water; override timeout set in the ArduPilot baseline
- [ ] Shadow mode on water: controller output logged and sane while the gate sends nothing
- [ ] Phase 4: station keeping wander <= 0.3 m (2-s average) and heading <= 3 deg RMS in the roughest water available
- [ ] Phase 4: a 40 N, 2 s push is recovered; a square path is tracked within 0.3 m

## Notes
- Weathervaning (point into the weather) exists but is **off by default** (C-008).

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-203, T-402..T-406)
