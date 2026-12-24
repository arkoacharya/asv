# asv_localization

The boat's position and heading: which sensor each comes from, what happens when that sensor fails,
and one smooth solution that everything downstream reads.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (bench next) | 3 | T-301, T-304 (part) | Python (D-023) | own process, plain node |

## Use

```bash
ros2 launch asv_bringup localization.launch.py          # boat.launch.py starts it too
ros2 topic echo /localization/navigation --once         # which sensor is in use, and why
ros2 param set /localization/navigation position_source um982     # vn200 | um982, any time
ros2 param set /localization/navigation heading_source um982
```

A parameter set this way lasts until the node restarts. To keep it, change
`asv_bringup/config/boat/navigation.yaml`.

## What it does

`/localization/navigation` is one plain node with three parts, the first two without ROS:

| Part | Job |
| --- | --- |
| `core/rules.py` | Judges every sensor: GOOD, WEAK (usable while nothing better is) or NONE, with the reason |
| `core/selector.py` | One selector for position, one for heading. A lost source is replaced at once; the selected one is used again after 5 s without a break |
| `core/estimator.py` | Gyro and accelerometer between fixes, corrected by the source in use. A new source never moves the boat: the difference is absorbed, then walked off at 0.2 m/s and 1 deg/s |

| A source is not used when | Position | Heading |
| --- | --- | --- |
| it sends nothing for `timeout_s` (1 s), or data that old | both | both |
| it reports itself invalid | no fix, no accuracy, sigma > 5 m | UM982: the driver's `valid` flag (C-005). VN-200: link down, IMU error |
| it contradicts the gyro by > 10 deg in 2 s | | UM982 not used, VN-200 WEAK |

**VN-200 heading is WEAK until its INS tracks.** A single-antenna INS finds true heading by moving:
VectorNav's quick-start guide asks for more than 5 m/s, which this boat never does. Until then the
unit gives a compass heading. It is used while the UM982 has none, shown amber, and reported in
every status message. Calibrate its magnetometer where it is mounted (`docs/sensors/vn200.md`).

With no usable source it coasts on the IMU (position 2 s, heading 10 s), then reports LOST and
`/odometry/local` stops. The controller goes neutral 0.3 s later.

## Topics

| Topic | Type | Notes |
| --- | --- | --- |
| in `/vn200/{imu,status,gnss/fix,gnss/velocity}`, `/um982/{fix,velocity,heading}` | drivers | nothing else reads these for position or heading |
| out `/odometry/local` | nav_msgs/Odometry, 50 Hz | metres from the datum, x east, y north. Holds and path following |
| out `/localization/navigation` | NavigationStatus, 5 Hz and on change | the same solution in latitude/longitude, source in use, reasons. The map, console tiles and mission checks |
| out `/localization/datum` | NavSatFix, latched | first position used |
| out `/system/events` + log | Event | WARN on every fallback or loss |

The controller also takes the accelerometer from `/vn200/imu` (disturbance observer). It does not
take position or heading from it.

## Tests

| Test | What |
| --- | --- |
| `test/` (43) | selection, timeout, invalid fix, fallback, coming back without flipping, mounting, estimator; the real node with mock messages |
| `asv_bringup/test/sim_sources.py` | both real drivers on their protocol simulators, each silenced in turn |

## Check on the boat

Remove the old build first: this package used to be CMake.
`rm -rf build/asv_localization install/asv_localization`

1. Outdoors, sky view: `position_source: vn200`, `heading_source: vn200`, `/odometry/local` at 50 Hz.
2. Point the bow along a known direction: `heading_deg` within 10 deg. If not, calibrate the magnetometer.
3. Pull the VN-200's USB: `level: 2` (LOST) within 3 s, and a WARN. Plug it in: back by itself.
4. Walk the boat round a marked square: the trail on the console's Chart closes within a few metres.

| Symptom | Cause |
| --- | --- |
| `no position received yet` for the VN-200 | no GNSS fix yet (it sends none indoors), or `vn200.launch.py` not running |
| `compass heading only` | normal on this boat, see above |
| UM982 `baseline not configured` or `not NARROW_INT` | antennas not mounted, or `gnss_main`/`gnss_aux` not measured in `extrinsics.yaml` |
| `... are N deg apart` | one heading is wrong. It does not switch by itself: two sensors cannot outvote each other |

## Design decisions

**One estimator instead of two `robot_localization` EKFs (D-029, replaces D-007 for now).**

| | Two EKFs (odom without GNSS position, map with it) | **One estimator, changes of source absorbed** |
| --- | --- | --- |
| GNSS jump reaches the controller | never | as a walk of 0.2 m/s |
| Long hold | the odom frame drifts with Doppler, so it needs the map -> odom bridge (T-408, not written) | stays where GNSS says |
| Change of source | not provided for; a biased heading drags the filter | its purpose, tested |
| Testing | parameters of a library | 300 lines, closed-form tests |

Revisit when the tracker needs a frame that never moves (Q-013).

**Two levels of usable (D-030).** PLAN.md accepted a VN-200 heading only while TRACKING. On this boat
that could mean no heading at all, so no hold. Accepting it silently would hide that it is a compass
near motor cables (D-004). WEAK does neither.

**A plain node, not a managed feature.** The manager restarts a feature that reports FAILED and gives
up after two tries; a minute without GNSS would end navigation for the run.

**Filter settings.** `position_psd 0.02`: a Doppler bias of 5 cm/s gives 0.25 m of offset instead of
0.76 m, for 1.4 cm more noise (simulated, white receiver noise; real GNSS error wanders more).

**Executor.** rclpy's events executor where available: 8 % of a core instead of 21 % (sandbox).

## Not here yet

`SetDatum`, TF `odom -> base_footprint`, NIS and Pixhawk cross-checks (T-303), both sensors in one replay.
