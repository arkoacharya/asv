// ROS 2 driver node for the VectorNav VN-200 (composable component asv::Vn200Driver).
//
// Thin wrapper: all device logic lives in the ROS-independent core (Vn200Device, Processor).
// One reader thread owns the serial port, decodes, timestamps and publishes; the executor
// thread only serves the status message and /diagnostics.
//
// Published (relative names; launch puts the node in the "vn200" namespace):
//   imu             sensor_msgs/Imu                  200 Hz, frame vn200_link (FLU), ENU orientation
//   ins/fix         sensor_msgs/NavSatFix            50 Hz, the unit's INS position
//   ins/velocity    geometry_msgs/TwistWithCovarianceStamped   ENU velocity (frame "enu")
//   gnss/fix        sensor_msgs/NavSatFix            5 Hz, the unit's own GNSS receiver, stamped at the fix epoch
//   gnss/velocity   geometry_msgs/TwistWithCovarianceStamped   ENU velocity from that receiver
//   mag             sensor_msgs/MagneticField        50 Hz, compensated field, tesla, frame vn200_link
//   mag_uncompensated sensor_msgs/MagneticField      50 Hz, raw field (for our own hard/soft-iron fit)
//   pressure        sensor_msgs/FluidPressure        10 Hz, Pa (inside the box; not used by the INS)
//   temperature     sensor_msgs/Temperature          10 Hz, deg C
//   time_reference  sensor_msgs/TimeReference        GNSS time of each GNSS packet
//   status          asv_interfaces/InertialStatus    5 Hz health summary
//   /diagnostics    diagnostic_msgs/DiagnosticArray  1 Hz
#include <pthread.h>
#include <sched.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "asv_interfaces/msg/inertial_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/magnetic_field.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/temperature.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "vn200_driver/decoder.hpp"
#include "vn200_driver/device.hpp"
#include "vn200_driver/frames.hpp"
#include "vn200_driver/processor.hpp"

namespace asv
{

using namespace std::chrono_literals;
using InertialStatus = asv_interfaces::msg::InertialStatus;
using diagnostic_msgs::msg::DiagnosticStatus;

namespace
{
builtin_interfaces::msg::Time toStamp(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return t;
}

const char * insModeName(uint8_t m)
{
  switch (m) {
    case InertialStatus::INS_NOT_TRACKING: return "not tracking";
    case InertialStatus::INS_ALIGNING: return "aligning";
    case InertialStatus::INS_TRACKING: return "tracking";
    case InertialStatus::INS_GNSS_LOST: return "GNSS lost";
  }
  return "?";
}

const char * linkName(uint8_t l)
{
  switch (l) {
    case InertialStatus::LINK_DISCONNECTED: return "disconnected";
    case InertialStatus::LINK_CONFIGURING: return "configuring";
    case InertialStatus::LINK_STREAMING: return "streaming";
    case InertialStatus::LINK_STALE: return "stale";
  }
  return "?";
}

std::string fmt(const char * f, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), f, v);
  return buf;
}
}  // namespace

class Vn200Driver : public rclcpp::Node
{
public:
  explicit Vn200Driver(const rclcpp::NodeOptions & options)
  : Node("vn200", options), diagnostics_(this, 1.0)
  {
    declareParameters();

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", qos);
    ins_fix_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("ins/fix", qos);
    ins_vel_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("ins/velocity", qos);
    gnss_fix_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("gnss/fix", qos);
    gnss_vel_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("gnss/velocity", qos);
    mag_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("mag", qos);
    mag_raw_pub_ = create_publisher<sensor_msgs::msg::MagneticField>("mag_uncompensated", qos);
    pressure_pub_ = create_publisher<sensor_msgs::msg::FluidPressure>("pressure", qos);
    temperature_pub_ = create_publisher<sensor_msgs::msg::Temperature>("temperature", qos);
    time_pub_ = create_publisher<sensor_msgs::msg::TimeReference>("time_reference", qos);
    status_pub_ = create_publisher<InertialStatus>("status", rclcpp::QoS(5).reliable());

    diagnostics_.setHardwareID("VN-200 (not connected)");
    diagnostics_.add("link", this, &Vn200Driver::diagnoseLink);
    diagnostics_.add("navigation", this, &Vn200Driver::diagnoseNavigation);
    diagnostics_.add("timing", this, &Vn200Driver::diagnoseTiming);

    const double status_hz = get_parameter("status_rate_hz").as_double();
    status_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(status_hz, 0.5)), [this]() {publishStatus();});

    reader_ = std::thread([this]() {readerLoop();});
  }

  ~Vn200Driver() override
  {
    running_ = false;
    wake_.notify_all();
    if (reader_.joinable()) {
      reader_.join();
    }
  }

private:
  // ---------------------------------------------------------------- parameters --------
  template<typename T>
  T param(const std::string & name, const T & default_value, const std::string & description)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = description;
    d.read_only = true;  // changing these needs a reconnect; restart the node instead
    return declare_parameter<T>(name, default_value, d);
  }

  void declareParameters()
  {
    using vn200::frames::kDegToRad;
    cfg_.port = param<std::string>("port", "/dev/asv/vn200", "Serial device (udev symlink)");
    const int baud = param<int>("baud", 921600, "Baud rate to run at; the driver switches the unit to it");
    const auto probe = param<std::vector<int64_t>>("probe_bauds",
        {921600, 115200, 230400, 460800, 57600, 38400, 19200, 9600},
        "Rates tried, in order, to find the unit");
    const int async_port = param<int>("async_port", 0,
        "VN-200 serial port for output: 0 = detect the one we are connected through, 1, 2, or 3 = both "
        "(3 needs the other port at a high enough baud too)");
    const int fast_div = param<int>("rate_divisors.fast", 4, "800 Hz / N for attitude+IMU (4 = 200 Hz)");
    const int ins_div = param<int>("rate_divisors.ins", 16, "800 Hz / N for INS solution (16 = 50 Hz), 0 off");
    const int gnss_div = param<int>("rate_divisors.gnss", 80, "800 Hz / N for GNSS+time (80 = 10 Hz), 0 off");
    const bool with_mag = param<bool>("outputs.magnetometer", true,
        "Add the magnetometer (compensated + uncompensated) to the INS output (needs rate_divisors.ins > 0)");
    const bool manage_ins = param<bool>("ins.manage", true, "Write INS Basic Configuration (reg 67)");
    const int scenario = param<int>("ins.scenario", 2, "0 AHRS, 1 INS with baro, 2 INS without baro");
    const bool aiding = param<bool>("ins.ahrs_aiding", true, "Magnetometer aids heading at low dynamics");
    const bool manage_ant = param<bool>("gnss_antenna.manage", false, "Write GNSS antenna offset (reg 57)");
    const auto ant = param<std::vector<double>>("gnss_antenna.offset_frd", {0.0, 0.0, 0.0},
        "Antenna position from the VN-200, metres, in the VN-200's own x-fwd/y-right/z-down axes");
    cfg_.persist_if_changed = param<bool>("persist_if_changed", true,
        "Save INS/antenna settings to flash (and reset once) only when they changed");

    frame_id_ = param<std::string>("frame_id", "vn200_link", "Frame of imu and ins/fix");
    gnss_frame_id_ = param<std::string>("gnss_frame_id", "vn200_gnss", "Frame of gnss/fix (its antenna)");
    world_frame_id_ = param<std::string>("velocity_frame_id", "enu",
        "Label for ENU velocities (local east-north-up, not a TF frame)");
    const std::string time_source = param<std::string>("time_source", "device",
        "'device': VN-200 clock mapped to host time (recommended); 'receive': arrival time (debug)");
    const bool trust_yaw = param<bool>("trust_yaw", false,
        "If false, yaw variance is inflated so no consumer can rely on VN-200 heading");
    const double untrusted_yaw_sd = param<double>("untrusted_yaw_stddev_rad", M_PI, "Yaw 1-sigma when not trusted");
    const double min_att_sd_deg = param<double>("min_attitude_stddev_deg", 0.05, "Floor on reported attitude sigma");
    const double gyro_sd = param<double>("angular_velocity_stddev", 0.002, "rad/s, per axis");
    const double accel_sd = param<double>("linear_acceleration_stddev", 0.03, "m/s^2, per axis");
    stale_timeout_s_ = param<double>("stale_timeout_s", 0.25, "No data for this long = stale");
    reconnect_timeout_s_ = param<double>("reconnect_timeout_s", 2.0, "No data for this long = reconnect");
    backoff_s_ = param<double>("reconnect_backoff_s", 1.0, "Wait between connection attempts");
    rt_priority_ = param<int>("realtime_priority", 0, "SCHED_FIFO priority for the reader thread, 0 = off");
    param<double>("status_rate_hz", 5.0, "Rate of the status message");

    auto check = [](bool ok, const std::string & what) {
        if (!ok) {
          throw std::invalid_argument("vn200: invalid parameter: " + what);
        }
      };
    check(vn200::SerialPort::isSupportedBaud(static_cast<uint32_t>(baud)), "baud");
    check(async_port >= 0 && async_port <= 3, "async_port");
    check(fast_div >= 1 && fast_div <= 800, "rate_divisors.fast");
    check(ins_div >= 0 && ins_div <= 8000, "rate_divisors.ins");
    check(gnss_div >= 0 && gnss_div <= 8000, "rate_divisors.gnss");
    check(scenario >= 0 && scenario <= 2, "ins.scenario");
    check(ant.size() == 3, "gnss_antenna.offset_frd needs 3 values");
    check(time_source == "device" || time_source == "receive", "time_source");

    cfg_.baud = static_cast<uint32_t>(baud);
    cfg_.probe_bauds.clear();
    for (auto b : probe) {
      cfg_.probe_bauds.push_back(static_cast<uint32_t>(b));
    }
    cfg_.outputs = vn200::makeStandardOutputs(static_cast<uint16_t>(fast_div),
        static_cast<uint16_t>(ins_div), static_cast<uint16_t>(gnss_div),
        uint8_t{3},  // placeholder: DeviceConfig::async_port decides the port at connect time
        with_mag);
    cfg_.async_port = static_cast<uint8_t>(async_port);
    if (with_mag && ins_div == 0) {
      RCLCPP_WARN(get_logger(), "outputs.magnetometer is on but rate_divisors.ins is 0: no magnetometer data");
    }
    if (manage_ins) {
      cfg_.ins = vn200::InsBasicConfig{static_cast<uint8_t>(scenario), aiding, false};
    }
    if (manage_ant) {
      cfg_.gnss_antenna_offset_m = std::array<double, 3>{ant[0], ant[1], ant[2]};
    }
    expected_imu_hz_ = cfg_.outputs[0].rateHz();

    proc_params_.use_device_clock = time_source == "device";
    proc_params_.min_attitude_stddev_rad = min_att_sd_deg * kDegToRad;
    if (!trust_yaw) {
      proc_params_.yaw_stddev_override_rad = untrusted_yaw_sd;
    }
    processor_ = vn200::Processor(proc_params_);
    gyro_var_ = gyro_sd * gyro_sd;
    accel_var_ = accel_sd * accel_sd;
  }

  // ---------------------------------------------------------------- reader thread -----
  void readerLoop()
  {
    if (rt_priority_ > 0) {
      sched_param sp{};
      sp.sched_priority = rt_priority_;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        RCLCPP_WARN(get_logger(), "could not set SCHED_FIFO priority %d (needs rtprio limits); "
          "continuing at normal priority", rt_priority_);
      }
    }
    vn200::Vn200Device device([this](vn200::LogLevel level, const std::string & text) {
        switch (level) {
          case vn200::LogLevel::kDebug: RCLCPP_DEBUG(get_logger(), "%s", text.c_str()); break;
          case vn200::LogLevel::kInfo: RCLCPP_INFO(get_logger(), "%s", text.c_str()); break;
          case vn200::LogLevel::kWarn: RCLCPP_WARN(get_logger(), "%s", text.c_str()); break;
          case vn200::LogLevel::kError: RCLCPP_ERROR(get_logger(), "%s", text.c_str()); break;
        }
      });

    bool connected = false;
    auto last_data = std::chrono::steady_clock::now();
    while (running_ && rclcpp::ok()) {
      if (!connected) {
        link_ = InertialStatus::LINK_CONFIGURING;
        try {
          const vn200::DeviceInfo info = device.connect(cfg_);
          processor_.reset();
          {
            std::lock_guard<std::mutex> lock(mutex_);
            info_ = info;
            latency_timer_ms_ = device.port().latencyTimerMs();
          }
          diagnostics_.setHardwareID(info.model + " s/n " + info.serial_number);
          RCLCPP_INFO(get_logger(), "%s s/n %s firmware %s on %s at %u baud (VN-200 port %u), link load %.0f%%",
            info.model.c_str(), info.serial_number.c_str(), info.firmware.c_str(),
            cfg_.port.c_str(), info.baud, unsigned(info.serial_port), 100.0 * vn200::linkLoad(cfg_.outputs, info.baud));
          connected = true;
          link_ = InertialStatus::LINK_STREAMING;
          last_data = std::chrono::steady_clock::now();
        } catch (const std::exception & e) {
          link_ = InertialStatus::LINK_DISCONNECTED;
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "VN-200: %s", e.what());
          device.disconnect();
          std::unique_lock<std::mutex> lock(wake_mutex_);
          wake_.wait_for(lock, std::chrono::duration<double>(backoff_s_), [this]() {return !running_;});
          continue;
        }
      }

      try {
        bool got_data = false;
        device.poll(50ms, [&](vn200::Frame & frame) {got_data |= handleFrame(frame, device);});
        const auto now = std::chrono::steady_clock::now();
        if (got_data) {
          last_data = now;
          link_ = InertialStatus::LINK_STREAMING;
        }
        const double silent = std::chrono::duration<double>(now - last_data).count();
        if (silent > stale_timeout_s_ && link_ == InertialStatus::LINK_STREAMING) {
          link_ = InertialStatus::LINK_STALE;
          RCLCPP_WARN(get_logger(), "VN-200 data stale (%.2f s without a packet)", silent);
        }
        if (silent > reconnect_timeout_s_) {
          RCLCPP_ERROR(get_logger(), "VN-200 silent for %.1f s, reconnecting", silent);
          device.disconnect();
          connected = false;
          forgetHealth();
          ++reconnects_;
        }
      } catch (const std::exception & e) {
        if (running_ && rclcpp::ok()) {  // not just the device going away during shutdown
          RCLCPP_ERROR(get_logger(), "VN-200 link lost: %s", e.what());
        }
        device.disconnect();
        connected = false;
        link_ = InertialStatus::LINK_DISCONNECTED;
        forgetHealth();
        ++reconnects_;
      }
    }
    device.disconnect();
  }

  /// Drop everything learned from the previous session so status never shows stale health.
  void forgetHealth()
  {
    processor_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    health_ = vn200::Health{};
  }

  /// Returns true if the frame carried sensor data.
  bool handleFrame(vn200::Frame & frame, const vn200::Vn200Device & device)
  {
    if (frame.kind == vn200::Frame::Kind::kAscii) {
      const std::string text(frame.bytes.begin(), frame.bytes.end());
      if (text.rfind("$VNERR", 0) == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "VN-200 reported %s", text.c_str());
      }
      return false;
    }
    const auto m = vn200::decodeBinary(frame.bytes.data(), frame.bytes.size());
    if (!m) {
      return false;
    }
    const auto out = processor_.process(*m, frame.rx_time_ns, device.port().baud());
    publish(out);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      health_ = processor_.health();
      clock_error_ppm_ = processor_.clock().deviceClockErrorPpm();
      jitter_ms_ = processor_.clock().latencyStdS() * 1e3;
      clock_resets_ = processor_.clock().resets();
      framer_ = device.framerStats();
    }
    return true;
  }

  void publish(const vn200::Processor::Output & out)
  {
    if (out.imu) {
      const auto & s = *out.imu;
      auto msg = std::make_unique<sensor_msgs::msg::Imu>();
      msg->header.stamp = toStamp(s.stamp_ns);
      msg->header.frame_id = frame_id_;
      if (s.has_orientation) {
        msg->orientation.x = s.orientation_enu_flu.x();
        msg->orientation.y = s.orientation_enu_flu.y();
        msg->orientation.z = s.orientation_enu_flu.z();
        msg->orientation.w = s.orientation_enu_flu.w();
        std::copy(s.orientation_covariance.begin(), s.orientation_covariance.end(),
          msg->orientation_covariance.begin());
      } else {
        msg->orientation_covariance[0] = -1.0;  // REP-145: no orientation estimate
      }
      msg->angular_velocity.x = s.angular_velocity_flu.x();
      msg->angular_velocity.y = s.angular_velocity_flu.y();
      msg->angular_velocity.z = s.angular_velocity_flu.z();
      msg->linear_acceleration.x = s.linear_acceleration_flu.x();
      msg->linear_acceleration.y = s.linear_acceleration_flu.y();
      msg->linear_acceleration.z = s.linear_acceleration_flu.z();
      for (int i = 0; i < 3; ++i) {
        msg->angular_velocity_covariance[i * 4] = gyro_var_;
        msg->linear_acceleration_covariance[i * 4] = accel_var_;
      }
      imu_pub_->publish(std::move(msg));
      ++imu_count_;
    }
    if (out.ins) {
      const auto & s = *out.ins;
      const bool usable = s.status.gnss_fix &&
        (s.status.mode == vn200::InsMode::kTracking || s.status.mode == vn200::InsMode::kAligning);
      auto fix = std::make_unique<sensor_msgs::msg::NavSatFix>();
      fix->header.stamp = toStamp(s.stamp_ns);
      fix->header.frame_id = frame_id_;
      fix->status.status = usable ? sensor_msgs::msg::NavSatStatus::STATUS_FIX :
        sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
      fix->status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
      fix->latitude = s.latitude_deg;
      fix->longitude = s.longitude_deg;
      fix->altitude = s.altitude_m;
      setPositionCovariance(*fix, Eigen::Vector3d::Constant(s.position_sigma_m));
      ins_fix_pub_->publish(std::move(fix));

      auto vel = std::make_unique<geometry_msgs::msg::TwistWithCovarianceStamped>();
      vel->header.stamp = toStamp(s.stamp_ns);
      vel->header.frame_id = world_frame_id_;
      vel->twist.twist.linear.x = s.velocity_enu.x();
      vel->twist.twist.linear.y = s.velocity_enu.y();
      vel->twist.twist.linear.z = s.velocity_enu.z();
      setVelocityCovariance(*vel, s.velocity_sigma_mps);
      ins_vel_pub_->publish(std::move(vel));
    }
    if (out.gnss) {
      const auto & s = *out.gnss;
      auto fix = std::make_unique<sensor_msgs::msg::NavSatFix>();
      fix->header.stamp = toStamp(s.stamp_ns);
      fix->header.frame_id = gnss_frame_id_;
      fix->status.status = s.fix >= 2 ? sensor_msgs::msg::NavSatStatus::STATUS_FIX :
        sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
      fix->status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
      fix->latitude = s.latitude_deg;
      fix->longitude = s.longitude_deg;
      fix->altitude = s.altitude_m;
      setPositionCovariance(*fix, s.position_sigma_enu);
      gnss_fix_pub_->publish(std::move(fix));

      if (s.fix >= 2 && std::isfinite(s.velocity_enu.x())) {
        auto vel = std::make_unique<geometry_msgs::msg::TwistWithCovarianceStamped>();
        vel->header.stamp = toStamp(s.stamp_ns);
        vel->header.frame_id = world_frame_id_;
        vel->twist.twist.linear.x = s.velocity_enu.x();
        vel->twist.twist.linear.y = s.velocity_enu.y();
        vel->twist.twist.linear.z = s.velocity_enu.z();
        setVelocityCovariance(*vel, s.velocity_sigma_mps);
        gnss_vel_pub_->publish(std::move(vel));
      }
    }
    if (out.mag) {
      const auto & s = *out.mag;
      constexpr double kTeslaPerGauss = 1e-4;
      auto fill = [&](const Eigen::Vector3d & b) {
          auto msg = std::make_unique<sensor_msgs::msg::MagneticField>();
          msg->header.stamp = toStamp(s.stamp_ns);
          msg->header.frame_id = frame_id_;
          msg->magnetic_field.x = b.x() * kTeslaPerGauss;
          msg->magnetic_field.y = b.y() * kTeslaPerGauss;
          msg->magnetic_field.z = b.z() * kTeslaPerGauss;
          // Covariance left at zero = unknown (sensor_msgs/MagneticField convention).
          return msg;
        };
      mag_pub_->publish(fill(s.field_flu_gauss));
      if (s.has_uncompensated) {
        mag_raw_pub_->publish(fill(s.uncompensated_flu_gauss));
      }
    }
    if (out.env) {
      const auto & s = *out.env;
      if (std::isfinite(s.pressure_pa)) {
        auto msg = std::make_unique<sensor_msgs::msg::FluidPressure>();
        msg->header.stamp = toStamp(s.stamp_ns);
        msg->header.frame_id = frame_id_;
        msg->fluid_pressure = s.pressure_pa;
        msg->variance = 0.0;  // unknown
        pressure_pub_->publish(std::move(msg));
      }
      if (std::isfinite(s.temperature_c)) {
        auto msg = std::make_unique<sensor_msgs::msg::Temperature>();
        msg->header.stamp = toStamp(s.stamp_ns);
        msg->header.frame_id = frame_id_;
        msg->temperature = s.temperature_c;
        msg->variance = 0.0;  // unknown
        temperature_pub_->publish(std::move(msg));
      }
    }
    if (out.time) {
      auto t = std::make_unique<sensor_msgs::msg::TimeReference>();
      t->header.stamp = toStamp(out.time->stamp_ns);
      t->header.frame_id = frame_id_;
      t->time_ref = toStamp(out.time->utc_ns);
      t->source = "vn200_gnss";
      time_pub_->publish(std::move(t));
    }
  }

  static void setPositionCovariance(sensor_msgs::msg::NavSatFix & fix, const Eigen::Vector3d & sigma_enu)
  {
    if (!sigma_enu.allFinite()) {
      fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      return;
    }
    fix.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
    for (int i = 0; i < 3; ++i) {
      fix.position_covariance[i * 4] = sigma_enu[i] * sigma_enu[i];
    }
  }

  static void setVelocityCovariance(geometry_msgs::msg::TwistWithCovarianceStamped & v, double sigma)
  {
    const double var = std::isfinite(sigma) ? sigma * sigma : 1e6;
    for (int i = 0; i < 3; ++i) {
      v.twist.covariance[i * 7] = var;
      v.twist.covariance[(i + 3) * 7] = 1e6;  // angular part not measured
    }
  }

  // ---------------------------------------------------------------- status ------------
  void publishStatus()
  {
    const auto now_steady = std::chrono::steady_clock::now();
    const uint64_t count = imu_count_.load();
    if (last_rate_time_.time_since_epoch().count() != 0) {
      const double dt = std::chrono::duration<double>(now_steady - last_rate_time_).count();
      if (dt > 0) {
        imu_rate_hz_ = static_cast<float>(double(count - last_rate_count_) / dt);
      }
    }
    last_rate_time_ = now_steady;
    last_rate_count_ = count;

    InertialStatus msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.link = link_.load();
    msg.reconnects = reconnects_.load();
    msg.imu_rate_hz = imu_rate_hz_.load();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    std::lock_guard<std::mutex> lock(mutex_);
    msg.serial_number = info_.serial_number;
    if (health_.ins_status) {
      const auto & s = *health_.ins_status;
      msg.ins_mode = static_cast<uint8_t>(s.mode);
      msg.ins_gnss_fix = s.gnss_fix;
      msg.imu_error = s.imu_error;
      msg.mag_pres_error = s.mag_pres_error;
      msg.gnss_error = s.gnss_error;
      msg.filter_time_error = s.time_error;
    }
    msg.gnss_fix_type = health_.gnss_fix;
    msg.gnss_num_sats = health_.gnss_num_sats;
    msg.gnss_time_valid = health_.time_status && health_.time_status->date_valid;
    msg.yaw_stddev_deg = health_.ypr_sigma_deg ? (*health_.ypr_sigma_deg)[0] : nan;
    msg.pitch_stddev_deg = health_.ypr_sigma_deg ? (*health_.ypr_sigma_deg)[1] : nan;
    msg.roll_stddev_deg = health_.ypr_sigma_deg ? (*health_.ypr_sigma_deg)[2] : nan;
    msg.position_stddev_m = health_.ins_position_sigma_m.value_or(nan);
    msg.velocity_stddev_mps = health_.ins_velocity_sigma_mps.value_or(nan);
    msg.temperature_c = health_.temperature_c.value_or(nan);
    msg.gravity_angle_deg = static_cast<float>(health_.gravity_angle_deg);
    msg.clock_error_ppm = static_cast<float>(clock_error_ppm_);
    msg.latency_jitter_ms = static_cast<float>(jitter_ms_);
    msg.host_minus_gnss_ms = health_.host_minus_gnss_ms;
    msg.crc_errors = framer_.crc_errors;
    status_pub_->publish(msg);
  }

  void diagnoseLink(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    const uint8_t link = link_.load();
    std::lock_guard<std::mutex> lock(mutex_);
    if (link == InertialStatus::LINK_STREAMING) {
      const double rate = imu_rate_hz_.load();
      if (rate < 0.9 * expected_imu_hz_) {
        stat.summaryf(DiagnosticStatus::WARN, "IMU rate %.1f Hz, expected %.0f", rate, expected_imu_hz_);
      } else {
        stat.summary(DiagnosticStatus::OK, "streaming");
      }
    } else if (link == InertialStatus::LINK_STALE) {
      stat.summary(DiagnosticStatus::ERROR, "connected but no data");
    } else {
      stat.summary(DiagnosticStatus::ERROR, linkName(link));
    }
    stat.add("port", cfg_.port);
    stat.add("baud", info_.baud);
    stat.add("VN-200 serial port", int(info_.serial_port));
    stat.add("model", info_.model);
    stat.add("firmware", info_.firmware);
    stat.add("IMU rate (Hz)", fmt("%.1f", imu_rate_hz_.load()));
    stat.add("CRC errors", framer_.crc_errors);
    stat.add("discarded bytes", framer_.discarded_bytes);
    stat.add("reconnects", reconnects_.load());
    stat.add("USB latency timer (ms)", latency_timer_ms_);
    if (latency_timer_ms_ > 1) {
      stat.mergeSummary(DiagnosticStatus::WARN, "USB latency timer above 1 ms: install udev rules");
    }
  }

  void diagnoseNavigation(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!health_.ins_status) {
      stat.summary(DiagnosticStatus::STALE, "no INS status yet");
      return;
    }
    const auto & s = *health_.ins_status;
    const uint8_t mode = static_cast<uint8_t>(s.mode);
    if (s.imu_error || s.mag_pres_error) {
      stat.summary(DiagnosticStatus::ERROR, s.imu_error ? "unit reports an IMU error" :
        "unit reports a magnetometer/pressure error");
    } else if (health_.gravity_angle_deg > 10.0) {
      stat.summary(DiagnosticStatus::ERROR,
        "measured gravity disagrees with attitude: frame conversion or mounting is wrong");
    } else if (s.gnss_error) {
      // The VN-200 sets this when its receiver has no fix / no PPS, which is normal without
      // sky view (first bench run, 2026-11-29). A real receiver fault looks the same, so it is
      // a warning that says where to look, not an error.
      stat.summaryf(DiagnosticStatus::WARN, "INS %s, VN-200 GNSS reports an error: no fix or PPS "
        "(normal indoors; outdoors check its antenna)", insModeName(mode));
    } else if (s.mode == vn200::InsMode::kTracking) {
      stat.summary(DiagnosticStatus::OK, "INS tracking");
    } else {
      stat.summaryf(DiagnosticStatus::WARN, "INS %s (roll/pitch less accurate in waves)", insModeName(mode));
    }
    stat.add("GNSS error flag", s.gnss_error ? "yes" : "no");
    stat.add("INS mode", insModeName(mode));
    stat.add("INS GNSS fix", s.gnss_fix ? "yes" : "no");
    stat.add("GNSS fix type", int(health_.gnss_fix));
    stat.add("satellites", int(health_.gnss_num_sats));
    if (health_.ypr_sigma_deg) {
      stat.add("roll sigma (deg)", fmt("%.3f", (*health_.ypr_sigma_deg)[2]));
      stat.add("pitch sigma (deg)", fmt("%.3f", (*health_.ypr_sigma_deg)[1]));
      stat.add("yaw sigma (deg)", fmt("%.2f", (*health_.ypr_sigma_deg)[0]));
    }
    stat.add("gravity check (deg)", fmt("%.2f", health_.gravity_angle_deg));
    stat.add("|a| averaged (m/s^2)", fmt("%.3f", health_.accel_norm_mps2));
    if (health_.temperature_c) {
      stat.add("temperature (C)", fmt("%.1f", *health_.temperature_c));
    }
    if (health_.mag_norm_ut) {
      stat.add("|B| (uT)", fmt("%.1f", *health_.mag_norm_ut));
    }
  }

  void diagnoseTiming(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!proc_params_.use_device_clock) {
      stat.summary(DiagnosticStatus::WARN, "stamping with receive time (time_source=receive)");
    } else if (std::abs(clock_error_ppm_) > 200.0) {
      stat.summary(DiagnosticStatus::WARN, "implausible clock drift: host clock being slewed?");
    } else {
      stat.summary(DiagnosticStatus::OK, "device clock mapped to host time");
    }
    stat.add("VN-200 clock error (ppm)", fmt("%+.1f", clock_error_ppm_));
    stat.add("transport jitter removed (ms)", fmt("%.3f", jitter_ms_));
    stat.add("clock resets", clock_resets_);
    stat.add("host minus GNSS (ms)",
      std::isnan(health_.host_minus_gnss_ms) ? std::string("unknown") : fmt("%+.1f", health_.host_minus_gnss_ms));
    stat.add("IMU stamp fixups", health_.stamp_fixups);
    if (!std::isnan(health_.host_minus_gnss_ms) && std::abs(health_.host_minus_gnss_ms) > 100.0) {
      stat.mergeSummary(DiagnosticStatus::WARN, "host clock not disciplined to GNSS (set up chrony + PPS)");
    }
  }

  // ---------------------------------------------------------------- members -----------
  vn200::DeviceConfig cfg_;
  vn200::Processor::Params proc_params_;
  vn200::Processor processor_;
  std::string frame_id_, gnss_frame_id_, world_frame_id_;
  double stale_timeout_s_{0.25}, reconnect_timeout_s_{2.0}, backoff_s_{1.0};
  int rt_priority_{0};
  double gyro_var_{0}, accel_var_{0};
  double expected_imu_hz_{200.0};

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr ins_fix_pub_, gnss_fix_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr ins_vel_pub_, gnss_vel_pub_;
  rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_pub_, mag_raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::FluidPressure>::SharedPtr pressure_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Temperature>::SharedPtr temperature_pub_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr time_pub_;
  rclcpp::Publisher<InertialStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  diagnostic_updater::Updater diagnostics_;

  std::thread reader_;
  std::atomic<bool> running_{true};
  std::mutex wake_mutex_;
  std::condition_variable wake_;
  std::atomic<uint8_t> link_{InertialStatus::LINK_DISCONNECTED};
  std::atomic<uint32_t> reconnects_{0};
  std::atomic<uint64_t> imu_count_{0};
  std::atomic<float> imu_rate_hz_{0.0f};

  // Shared between the reader thread and the executor (guarded by mutex_).
  std::mutex mutex_;
  vn200::DeviceInfo info_;
  vn200::Health health_;
  vn200::FramerStats framer_;
  double clock_error_ppm_{0}, jitter_ms_{0};
  uint64_t clock_resets_{0};
  int latency_timer_ms_{-1};

  // Executor-thread only.
  std::chrono::steady_clock::time_point last_rate_time_{};
  uint64_t last_rate_count_{0};
};

}  // namespace asv

RCLCPP_COMPONENTS_REGISTER_NODE(asv::Vn200Driver)
