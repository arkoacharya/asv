// WGS-84 geodesy and the one local projection the stack uses. ROS-free, header-only.
//
// The map frame is a local east-north-up tangent plane whose origin is the datum (the first
// good GNSS fix after boot, see the architecture: "State estimation and frames"). Every
// node that converts between latitude/longitude and metres uses this class, so there is
// exactly one datum and one projection in the system.
//
// Accuracy: exact (to floating point) at any distance; the plane's "north" is true north at
// the datum. Over a 500 m course the difference from local true north is ~0.002 deg.
#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

#include "asv_common/angles.hpp"

namespace asv::common
{

namespace wgs84
{
constexpr double kA = 6378137.0;                  // semi-major axis [m]
constexpr double kF = 1.0 / 298.257223563;        // flattening
constexpr double kE2 = kF * (2.0 - kF);           // first eccentricity squared
}  // namespace wgs84

struct Geodetic
{
  double lat_deg{0.0};
  double lon_deg{0.0};
  double alt_m{0.0};  // ellipsoidal height
};

struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

inline Vec3 geodetic_to_ecef(const Geodetic & g)
{
  const double lat = deg2rad(g.lat_deg);
  const double lon = deg2rad(g.lon_deg);
  const double s = std::sin(lat);
  const double c = std::cos(lat);
  const double n = wgs84::kA / std::sqrt(1.0 - wgs84::kE2 * s * s);
  return {(n + g.alt_m) * c * std::cos(lon),
    (n + g.alt_m) * c * std::sin(lon),
    (n * (1.0 - wgs84::kE2) + g.alt_m) * s};
}

/// Iterative inverse; sub-millimetre after 3 iterations near the surface, valid at the poles.
inline Geodetic ecef_to_geodetic(const Vec3 & p)
{
  const double lon = std::atan2(p.y, p.x);
  const double r = std::hypot(p.x, p.y);
  double lat = std::atan2(p.z, r * (1.0 - wgs84::kE2));
  double h = 0.0;
  for (int i = 0; i < 8; ++i) {
    const double s = std::sin(lat);
    const double c = std::cos(lat);
    const double n = wgs84::kA / std::sqrt(1.0 - wgs84::kE2 * s * s);
    h = r * c + p.z * s - wgs84::kA * std::sqrt(1.0 - wgs84::kE2 * s * s);
    const double next = std::atan2(p.z, r * (1.0 - wgs84::kE2 * n / (n + h)));
    const bool done = std::abs(next - lat) < 1e-14;
    lat = next;
    if (done) {
      break;
    }
  }
  return {rad2deg(lat), rad2deg(lon), h};
}

/// East-north-up plane tangent to the ellipsoid at the datum.
class LocalTangentPlane
{
public:
  explicit LocalTangentPlane(const Geodetic & datum)
  : datum_(datum)
  {
    if (!std::isfinite(datum.lat_deg) || !std::isfinite(datum.lon_deg) ||
      !std::isfinite(datum.alt_m) || std::abs(datum.lat_deg) > 90.0 ||
      std::abs(datum.lon_deg) > 180.0)
    {
      throw std::invalid_argument("LocalTangentPlane: datum is not a valid position");
    }
    origin_ = geodetic_to_ecef(datum);
    const double lat = deg2rad(datum.lat_deg);
    const double lon = deg2rad(datum.lon_deg);
    const double sl = std::sin(lat);
    const double cl = std::cos(lat);
    const double so = std::sin(lon);
    const double co = std::cos(lon);
    // Rows are the east, north and up unit vectors expressed in ECEF.
    r_ = {{{-so, co, 0.0}, {-sl * co, -sl * so, cl}, {cl * co, cl * so, sl}}};
  }

  const Geodetic & datum() const {return datum_;}

  /// Geodetic -> (east, north, up) metres.
  Vec3 to_enu(const Geodetic & g) const
  {
    const Vec3 p = geodetic_to_ecef(g);
    const double d[3] = {p.x - origin_.x, p.y - origin_.y, p.z - origin_.z};
    return {dot(r_[0], d), dot(r_[1], d), dot(r_[2], d)};
  }

  /// (east, north, up) metres -> geodetic.
  Geodetic to_geodetic(const Vec3 & enu) const
  {
    const double v[3] = {enu.x, enu.y, enu.z};
    Vec3 p{origin_.x, origin_.y, origin_.z};
    // Transpose of r_: ECEF offset = sum_k v[k] * row_k.
    p.x += r_[0][0] * v[0] + r_[1][0] * v[1] + r_[2][0] * v[2];
    p.y += r_[0][1] * v[0] + r_[1][1] * v[1] + r_[2][1] * v[2];
    p.z += r_[0][2] * v[0] + r_[1][2] * v[1] + r_[2][2] * v[2];
    return ecef_to_geodetic(p);
  }

private:
  static double dot(const std::array<double, 3> & a, const double * b)
  {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  }

  Geodetic datum_;
  Vec3 origin_;
  std::array<std::array<double, 3>, 3> r_{};
};

}  // namespace asv::common
