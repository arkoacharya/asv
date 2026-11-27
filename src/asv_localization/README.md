# asv_localization

GNSS front end, two robot_localization EKFs (config), localization health monitor.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 3 | T-301..T-304 | C++ + config | Estimation and world |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Turns raw GNSS and IMU data into the navigation state, in metres, in REP-105 frames:
`map -> odom -> base_footprint -> base_link` (D-005). Two `robot_localization` EKFs (D-007):
the **odom EKF** never sees GNSS position (smooth, never jumps; the controller runs here,
C-008) and the **map EKF** adds it (ties `odom` to the world). One datum, one projection
(`asv_common::LocalTangentPlane`).

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `gnss_frontend` | component (C++) | Epoch timing; lever arm with VN-200 attitude (p_ref = p_ant - R r_ant); datum = first good fix (`SetDatum` srv); tangent-plane conversion; compass -> ENU heading + baseline mounting offset; Doppler pass-through; drops heading when not `valid` |
| `localization_monitor` | component (C++) | NIS of every GNSS update vs. chi-square; UM982 vs. VN-200 GNSS; UM982 heading vs. integrated VN-200 yaw rate; Jetson EKF vs. Pixhawk EKF -> OK / DEGRADED / LOST |
| `config/ekf_odom.yaml, ekf_map.yaml` | robot_localization config | 2D mode, 50 Hz, `smooth_lagged_data` with 1 s history, Mahalanobis rejection |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/um982/fix, /um982/heading, /um982/velocity` | see um982_driver |  |
| `/vn200/imu, /vn200/gnss/fix` | see vn200_driver | Attitude for the lever arm; independent fix for the cross-check |
| `/mavros/...` | Pixhawk estimate | Cross-check only |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/gnss/pose` | geometry_msgs/PoseWithCovarianceStamped | `map` frame, lever-arm corrected reference point |
| `/gnss/heading` | sensor_msgs/Imu | Yaw only (ENU), other fields marked unused |
| `/gnss/velocity` | geometry_msgs/TwistWithCovarianceStamped | Doppler |
| `/localization/datum` | sensor_msgs/NavSatFix | Transient-local; the one datum |
| `/odometry/local, /odometry/global` | nav_msgs/Odometry | Odom and map EKF outputs |
| `/tf` | `map -> odom`, `odom -> base_footprint` | From the EKFs |
| `/localization/health` | asv_interfaces/SystemHealth | OK / DEGRADED / LOST with reasons |

## Parameters and config

- Antenna positions from `asv_bringup/config/boat/extrinsics.yaml` (via TF, never copied).
- NIS thresholds, cross-check tolerances: declared parameters, checked by `check_config`.

## Exit criteria

- [ ] Unit tests: lever arm, heading conversion, datum, NIS maths
- [ ] Replay: an injected 0.6 m GNSS jump moves `map -> odom` but not `odom -> base_footprint`
- [ ] Water: a recorded loop closes within 1 m; heading agrees with the Pixhawk within 2 deg
- [ ] Monitor flags each injected fault (replay)

## Notes
- Why our own front end instead of `navsat_transform`: explicit lever arm, timing and heading conventions (D-006).

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-301..T-304)
