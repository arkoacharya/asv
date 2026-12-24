# asv_common

ROS-free helpers every package uses, in C++ (header-only) and Python, tested against the same
values so the two sides cannot drift.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| implemented (106 unit tests; the vehicle output model checked against ArduPilot Rover 4.7.3 SITL) | 0 | T-002, T-414 | C++17 header-only + Python 3 | linked into every process |

## Purpose

Three rules from the architecture and the rx26 review need one shared implementation, or
each node would re-invent them slightly differently:

- **One datum, one projection** (D-005): latitude/longitude <-> metres only through
  `LocalTangentPlane`.
- **Never act on a dead input** (C-007): every input lives in a `StreamCache` and is read with
  `fresh(now)`.
- **Know how much to trust a hull number** (C-007): `tagged` values carry their source.

## Contents

| C++ (`#include "asv_common/..."`) | Python (`asv_common....`) | What |
| --- | --- | --- |
| `angles.hpp` | `angles` | `wrap_pi`, `wrap_2pi`, `angle_diff`, compass (deg, true north, clockwise) <-> ENU yaw (rad) |
| `geo.hpp` | `geo` | WGS-84 geodetic <-> ECEF, `LocalTangentPlane` (east-north-up at the datum) |
| `stream_cache.hpp` | `stream_cache` | Latest sample by stamp; `fresh(now)` empty when older than max age or too far in the future; counts out-of-order and stale reads; thread-safe |
| — | `tagged` | `{value, source, note}` hull numbers: `load_tagged`, `guesses`, `untag`, `summary` |
| — | `vehicle` | The vehicle mapping (T-414, D-027): OmniX frame facts (corner = motor number, mixer factors), the configuration file (thrusters by corner: output, direction, label, spin-check; RC functions; PWM range; RC calibration read from the Pixhawk), validation, fingerprint, the ArduPilot parameters it means (`plan`, `from_params`), stick and servo arithmetic as RC_Channel / SRV_Channel (`stick_norm`, `stick_pwm` for the gate, `servo_pwm`), `predict_outputs` (Rover OmniX in MANUAL, within 1 us of SITL), the spin-test solver and the RC channel detector; `load_active()` for every reader |

## Use

```cmake
find_package(asv_common REQUIRED)
target_link_libraries(my_core asv_common::asv_common)
```

```cpp
#include "asv_common/stream_cache.hpp"
asv::common::StreamCache<sensor_msgs::msg::Imu> imu_{200'000'000};  // 0.2 s max age
// callback: imu_.put(*msg, rclcpp::Time(msg->header.stamp).nanoseconds());
// loop:     if (auto imu = imu_.fresh(now().nanoseconds())) { ... } else { /* degrade */ }
```

```python
from asv_common.geo import Geodetic, LocalTangentPlane
ltp = LocalTangentPlane(Geodetic(lat, lon, alt))
east, north, up = ltp.to_enu(Geodetic(lat2, lon2, alt2))
```

## Tests

```bash
colcon test --packages-select asv_common && colcon test-result --verbose
```

`test/test_vehicle.py` (74): the repo's `vehicle.yaml` equals the built-in default; file round
trip and refusals; every validation rule; plans (a moved motor clears its old output, drive
functions cleared, frame and steer type fixed, one takeover channel, no aux function on a stick,
pitch moved off a stick, switches never reversed, missing parameters); `from_params` round trip;
stick arithmetic inverse for three calibrations, reversed or not; servo arithmetic; outputs
equal to 12 SITL measurements (saturation, astern with steer type 0 and 3, reversals, expo); the
solver on all 24 wirings x 16 direction sets, partial answers, nothing moved, two ESCs on one
thruster, labels kept with their thruster; the detector (reversed stick, two channels moving,
time-out, a switch read backwards); the active file and its fallback.
13 gtest cases (`test/test_common.cpp`) and 19 pytest cases (`test/test_common_py.py`):
wrap ranges, shortest rotation, compass conversion, ECEF known points (equator, pole = semi-
minor axis), round trips at 5 places, tangent-plane offsets against the meridional and prime-
vertical radii, 1.2 km course round trip at 1 um, StreamCache age/order/future/concurrency,
tagged validation.

## Links

- Conventions: `docs/conventions.md` (sections 5-7)
- Decisions: `PROJECT_MEMORY.md` D-005, C-007
