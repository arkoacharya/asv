# asv_common

ROS-free helpers every package uses, in C++ (header-only) and Python, tested against the same
values so the two sides cannot drift.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| implemented (32 unit tests) | 0 | T-002 | C++17 header-only + Python 3 | linked into every process |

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

13 gtest cases (`test/test_common.cpp`) and 19 pytest cases (`test/test_common_py.py`):
wrap ranges, shortest rotation, compass conversion, ECEF known points (equator, pole = semi-
minor axis), round trips at 5 places, tangent-plane offsets against the meridional and prime-
vertical radii, 1.2 km course round trip at 1 um, StreamCache age/order/future/concurrency,
tagged validation.

## Links

- Conventions: `docs/conventions.md` (sections 5-7)
- Decisions: `PROJECT_MEMORY.md` D-005, C-007
