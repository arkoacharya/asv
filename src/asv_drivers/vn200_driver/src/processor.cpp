#include "vn200_driver/processor.hpp"

#include <algorithm>
#include <cmath>

#include "vn200_driver/frames.hpp"

namespace vn200
{
namespace
{
Eigen::Vector3d toEigen(const Vec3f & v)
{
  return {double(v[0]), double(v[1]), double(v[2])};
}

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

Processor::Processor()
: Processor(Params{}) {}

Processor::Processor(const Params & params)
: params_(params), clock_(params.clock) {}

void Processor::reset()
{
  clock_.reset();
  health_ = Health{};
  last_imu_stamp_ns_ = std::numeric_limits<int64_t>::min();
  last_fix_gps_ns_ = 0;
  gravity_avg_enu_.setZero();
  gravity_init_ = false;
  last_attitude_stamp_ns_ = std::numeric_limits<int64_t>::min();
}

std::optional<int64_t> Processor::stampFor(uint64_t device_ns, int64_t rx_adjusted_ns) const
{
  if (!params_.use_device_clock) {
    return rx_adjusted_ns;
  }
  if (!clock_.ready()) {
    return std::nullopt;
  }
  return clock_.toHost(device_ns);
}

Processor::Output Processor::process(const Measurement & m, int64_t rx_time_ns, uint32_t baud)
{
  Output out;

  // Status that does not need a timestamp.
  if (m.ins_status_raw) {
    health_.ins_status = InsStatus::decode(*m.ins_status_raw);
  }
  if (m.time_status) {
    health_.time_status = TimeStatus::decode(*m.time_status);
  }
  if (m.ypr_u_deg) {
    health_.ypr_sigma_deg = *m.ypr_u_deg;
  }
  if (m.ins_pos_u) {
    health_.ins_position_sigma_m = *m.ins_pos_u;
  }
  if (m.ins_vel_u) {
    health_.ins_velocity_sigma_mps = *m.ins_vel_u;
  }
  if (m.temperature_c) {
    health_.temperature_c = *m.temperature_c;
  }
  if (m.pressure_kpa) {
    health_.pressure_kpa = *m.pressure_kpa;
  }
  if (m.gnss.fix) {
    health_.gnss_fix = *m.gnss.fix;
  }
  if (m.gnss.num_sats) {
    health_.gnss_num_sats = *m.gnss.num_sats;
  }

  // Remove the time the packet itself spent on the wire (10 bits per byte, 8N1).
  const int64_t tx_ns = baud ? static_cast<int64_t>(double(m.wire_bytes) * 10.0 / baud * 1e9) : 0;
  const int64_t rx_adjusted = rx_time_ns - tx_ns;

  if (!m.time_startup_ns && params_.use_device_clock) {
    ++health_.dropped_unsynced;  // misconfigured output: every packet must carry TimeStartup
    return out;
  }
  if (m.time_startup_ns) {
    clock_.update(*m.time_startup_ns, rx_adjusted);
  }
  const auto stamp = stampFor(m.time_startup_ns.value_or(0), rx_adjusted);
  if (!stamp) {
    ++health_.dropped_unsynced;
    return out;
  }

  // Inertial sample.
  if (m.angular_rate && m.accel) {
    ImuSample s;
    s.stamp_ns = *stamp;
    if (s.stamp_ns <= last_imu_stamp_ns_) {
      s.stamp_ns = last_imu_stamp_ns_ + 1000;  // keep strictly increasing for the EKF
      ++health_.stamp_fixups;
    }
    last_imu_stamp_ns_ = s.stamp_ns;
    s.angular_velocity_flu = frames::frdToFlu(toEigen(*m.angular_rate));
    s.linear_acceleration_flu = frames::frdToFlu(toEigen(*m.accel));
    if (m.ypr_deg) {
      s.has_orientation = true;
      s.orientation_enu_flu = frames::enuFluFromYprDeg(*m.ypr_deg);
      const frames::Rpy rpy = frames::rpyFromRotation(s.orientation_enu_flu.toRotationMatrix());
      last_roll_ = rpy.roll;
      last_pitch_ = rpy.pitch;
      last_attitude_stamp_ns_ = s.stamp_ns;
      const Vec3f sigma = m.ypr_u_deg ? *m.ypr_u_deg : Vec3f{5.0f, 1.0f, 1.0f};
      s.orientation_covariance = frames::orientationCovariance(
        sigma, params_.min_attitude_stddev_rad, params_.yaw_stddev_override_rad);

      // Rotate the measured specific force into ENU with the published orientation and
      // average it: wave accelerations are zero-mean in the world frame, so the average
      // must point straight up with magnitude g. A sign or axis error in any conversion
      // tilts it (by twice the attitude error) or flips it.
      const Eigen::Vector3d f_enu = s.orientation_enu_flu * s.linear_acceleration_flu;
      constexpr double kAlpha = 0.002;  // ~2.5 s at 200 Hz
      gravity_avg_enu_ = gravity_init_ ?
        Eigen::Vector3d(gravity_avg_enu_ + kAlpha * (f_enu - gravity_avg_enu_)) : f_enu;
      gravity_init_ = true;
      const double norm = gravity_avg_enu_.norm();
      if (norm > 1e-6) {
        health_.gravity_angle_deg =
          std::acos(std::clamp(gravity_avg_enu_.z() / norm, -1.0, 1.0)) / frames::kDegToRad;
        health_.accel_norm_mps2 = norm;
      }
    }
    out.imu = s;
    ++health_.imu_samples;
  }

  // INS navigation solution.
  if (m.ins_lla && m.ins_vel_ned) {
    InsSample s;
    s.stamp_ns = *stamp;
    s.status = m.ins_status_raw ? InsStatus::decode(*m.ins_status_raw) :
      health_.ins_status.value_or(InsStatus{});
    s.latitude_deg = (*m.ins_lla)[0];
    s.longitude_deg = (*m.ins_lla)[1];
    s.altitude_m = (*m.ins_lla)[2];
    s.velocity_enu = frames::nedToEnu(toEigen(*m.ins_vel_ned));
    s.position_sigma_m = m.ins_pos_u ? double(*m.ins_pos_u) : kNaN;
    s.velocity_sigma_mps = m.ins_vel_u ? double(*m.ins_vel_u) : kNaN;
    out.ins = s;
    ++health_.ins_samples;
  }

  // The VN-200's own GNSS receiver: stamp at the fix epoch, drop repeats.
  if (m.gnss.lla) {
    bool duplicate = false;
    bool at_epoch = false;
    int64_t gnss_stamp = *stamp;
    if (m.gnss.tow_ns && m.gnss.week) {
      const uint64_t fix_gps_ns = uint64_t(*m.gnss.week) * uint64_t(kNsPerWeek) + *m.gnss.tow_ns;
      duplicate = fix_gps_ns == last_fix_gps_ns_;
      if (!duplicate) {
        last_fix_gps_ns_ = fix_gps_ns;
        if (m.time_gps_ns && m.time_startup_ns && params_.use_device_clock) {
          const int64_t age = int64_t(*m.time_gps_ns) - int64_t(fix_gps_ns);
          if (age >= 0 && age < 2'000'000'000LL && uint64_t(age) <= *m.time_startup_ns) {
            gnss_stamp = clock_.toHost(*m.time_startup_ns - uint64_t(age));
            at_epoch = true;
          }
        }
      }
    }
    if (!duplicate) {
      GnssSample s;
      s.stamp_ns = gnss_stamp;
      s.stamped_at_fix_epoch = at_epoch;
      s.fix = m.gnss.fix.value_or(0);
      s.num_sats = m.gnss.num_sats.value_or(0);
      s.latitude_deg = (*m.gnss.lla)[0];
      s.longitude_deg = (*m.gnss.lla)[1];
      s.altitude_m = (*m.gnss.lla)[2];
      if (m.gnss.pos_u_ned) {
        // Sigmas are magnitudes per axis: NED -> ENU just swaps north and east.
        const auto & u = *m.gnss.pos_u_ned;
        s.position_sigma_enu = {double(u[1]), double(u[0]), double(u[2])};
      } else {
        s.position_sigma_enu = Eigen::Vector3d::Constant(kNaN);
      }
      s.velocity_enu = m.gnss.vel_ned ? frames::nedToEnu(toEigen(*m.gnss.vel_ned)) :
        Eigen::Vector3d::Constant(kNaN);
      s.velocity_sigma_mps = m.gnss.vel_u ? double(*m.gnss.vel_u) : kNaN;
      out.gnss = s;
      ++health_.gnss_samples;
    }
  }

  // Magnetometer: published for analysis (VN-200 yaw vs UM982 heading, D-004 note).
  if (m.mag) {
    MagSample s;
    s.stamp_ns = *stamp;
    s.field_flu_gauss = frames::frdToFlu(toEigen(*m.mag));
    if (m.uncomp_mag) {
      s.has_uncompensated = true;
      s.uncompensated_flu_gauss = frames::frdToFlu(toEigen(*m.uncomp_mag));
    }
    // Attitude older than 20 ms (or from the future) would tilt-compensate with the wrong
    // roll/pitch in waves; leave the heading undefined instead.
    const bool have_attitude = last_attitude_stamp_ns_ != std::numeric_limits<int64_t>::min();
    const int64_t age = have_attitude ? s.stamp_ns - last_attitude_stamp_ns_ : 0;
    if (have_attitude && age >= -1'000'000 && age <= 20'000'000) {
      s.magnetic_heading_rad = frames::magneticHeadingRad(s.field_flu_gauss, last_roll_, last_pitch_);
    }
    health_.mag_norm_ut = static_cast<float>(s.field_flu_gauss.norm() * 100.0);  // 1 G = 100 uT
    out.mag = s;
    ++health_.mag_samples;
  }

  if (m.pressure_kpa || m.temperature_c) {
    EnvSample s;
    s.stamp_ns = *stamp;
    s.temperature_c = m.temperature_c ? double(*m.temperature_c) : kNaN;
    s.pressure_pa = m.pressure_kpa ? double(*m.pressure_kpa) * 1000.0 : kNaN;
    out.env = s;
  }

  // GNSS time of this packet, for checking that the host clock is disciplined.
  if (m.time_gps_ns && m.time_status && TimeStatus::decode(*m.time_status).date_valid) {
    int leap = params_.default_leap_seconds;
    if (m.gnss.leap_seconds && *m.gnss.leap_seconds >= 10 && *m.gnss.leap_seconds <= 40) {
      leap = *m.gnss.leap_seconds;
    }
    TimeSample t;
    t.stamp_ns = *stamp;
    t.utc_ns = int64_t(*m.time_gps_ns) + kGpsEpochUnixS * 1'000'000'000LL -
      int64_t(leap) * 1'000'000'000LL;
    health_.host_minus_gnss_ms = double(t.stamp_ns - t.utc_ns) * 1e-6;
    out.time = t;
  }
  return out;
}

}  // namespace vn200
