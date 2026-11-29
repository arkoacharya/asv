// ROS 2 driver node for the Unicore UM982 (composable component asv::Um982Driver).
//
// Thin wrapper: all device logic lives in the ROS-independent core (Um982Device, Processor).
// One reader thread owns the serial port, decodes, stamps and publishes; the executor thread
// only serves the status message and /diagnostics.
//
// Published (relative names; launch puts the node in the "um982" namespace):
//   fix             sensor_msgs/NavSatFix            10 Hz, ANT1 (frame gnss_main), stamped at the GNSS epoch,
//                                                     ellipsoidal height, receiver sigmas as covariance
//   velocity        geometry_msgs/TwistWithCovarianceStamped   Doppler velocity, ENU (frame label "enu")
//   heading         asv_interfaces/GnssHeading       10 Hz, ANT1->ANT2 baseline, valid only at NARROW_INT
//                                                     with the baseline length checked (C-005)
//   time_reference  sensor_msgs/TimeReference        1 Hz, GNSS time vs host time
//   status          asv_interfaces/GnssStatus        5 Hz health summary
//   /diagnostics    diagnostic_msgs/DiagnosticArray  1 Hz
//
// Also hands coarse GNSS time to chrony (SHM refclock) so it can number the PPS pulses.
#include <pthread.h>
#include <sched.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "asv_interfaces/msg/gnss_heading.hpp"
#include "asv_interfaces/msg/gnss_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/time_reference.hpp"
#include "um982_driver/chrony_shm.hpp"
#include "um982_driver/decoder.hpp"
#include "um982_driver/device.hpp"
#include "um982_driver/processor.hpp"

namespace asv
{

using namespace std::chrono_literals;
using GnssStatus = asv_interfaces::msg::GnssStatus;
using GnssHeading = asv_interfaces::msg::GnssHeading;
using diagnostic_msgs::msg::DiagnosticStatus;
using sensor_msgs::msg::NavSatFix;
using sensor_msgs::msg::NavSatStatus;

namespace
{
builtin_interfaces::msg::Time toStamp(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  t.sec = static_cast<int32_t>(ns / 1'000'000'000LL);
  t.nanosec = static_cast<uint32_t>(ns % 1'000'000'000LL);
  return t;
}

std::string fmt(const char * f, double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), f, v);
  return buf;
}

const char * linkName(uint8_t l)
{
  switch (l) {
    case GnssStatus::LINK_DISCONNECTED: return "disconnected";
    case GnssStatus::LINK_CONFIGURING: return "configuring";
    case GnssStatus::LINK_STREAMING: return "streaming";
    case GnssStatus::LINK_STALE: return "stale";
  }
  return "?";
}

int8_t navSatStatus(const um982::FixSample & f)
{
  using um982::PosType;
  if (!f.has_fix) {
    return NavSatStatus::STATUS_NO_FIX;
  }
  switch (static_cast<PosType>(f.pos_type)) {
    case PosType::kSingle:
    case PosType::kFixedPos:
    case PosType::kFixedHeight:
      return NavSatStatus::STATUS_FIX;
    case PosType::kSbas:
      return NavSatStatus::STATUS_SBAS_FIX;
    default:
      return NavSatStatus::STATUS_GBAS_FIX;  // pseudorange differential, RTK, PPP
  }
}

uint16_t navSatService(const um982::FixSample & f)
{
  uint16_t s = 0;
  if (f.gps_glo_bds2_mask & 0x07) {s |= NavSatStatus::SERVICE_GPS;}
  if (f.gps_glo_bds2_mask & 0x30) {s |= NavSatStatus::SERVICE_GLONASS;}
  if ((f.gps_glo_bds2_mask & 0xC8) || (f.gal_bds3_mask & 0xF0)) {s |= NavSatStatus::SERVICE_COMPASS;}
  if (f.gal_bds3_mask & 0x07) {s |= NavSatStatus::SERVICE_GALILEO;}
  return s ? s : NavSatStatus::SERVICE_GPS;
}
}  // namespace

class Um982Driver : public rclcpp::Node
{
public:
  explicit Um982Driver(const rclcpp::NodeOptions & options)
  : Node("um982", options), diagnostics_(this, 1.0), chrony_(0)
  {
    declareParameters();

    const auto qos = rclcpp::QoS(rclcpp::KeepLast(20)).reliable();
    fix_pub_ = create_publisher<NavSatFix>("fix", qos);
    vel_pub_ = create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>("velocity", qos);
    heading_pub_ = create_publisher<GnssHeading>("heading", qos);
    time_pub_ = create_publisher<sensor_msgs::msg::TimeReference>("time_reference", qos);
    status_pub_ = create_publisher<GnssStatus>("status", rclcpp::QoS(5).reliable());

    diagnostics_.setHardwareID("UM982 (not connected)");
    diagnostics_.add("link", this, &Um982Driver::diagnoseLink);
    diagnostics_.add("position", this, &Um982Driver::diagnosePosition);
    diagnostics_.add("heading", this, &Um982Driver::diagnoseHeading);
    diagnostics_.add("timing", this, &Um982Driver::diagnoseTiming);

    const double status_hz = get_parameter("status_rate_hz").as_double();
    status_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / std::max(status_hz, 0.5)), [this]() {publishStatus();});

    reader_ = std::thread([this]() {readerLoop();});
  }

  ~Um982Driver() override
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
    cfg_.port = param<std::string>("port", "/dev/asv/um982", "Serial device (udev symlink)");
    const int baud = param<int>("baud", 115200, "Baud rate to run at; the driver switches the receiver port to it");
    const auto probe = param<std::vector<int64_t>>("probe_bauds",
        {115200, 460800, 921600, 230400, 57600, 38400, 19200, 9600}, "Rates tried, in order, to find the receiver");
    cfg_.receiver_port = param<std::string>("receiver_port", "",
        "Receiver port this link is (COM1/COM2/COM3); empty = detect");
    cfg_.position_rate_hz = param<double>("rates.position_hz", 10.0, "BESTNAVB rate (position + Doppler velocity)");
    cfg_.heading_rate_hz = param<double>("rates.heading_hz", 10.0, "UNIHEADINGB rate");
    cfg_.time_rate_hz = param<double>("rates.time_hz", 1.0, "RECTIMEB rate (leap seconds, clock status)");
    const std::string mode = param<std::string>("settings.rover_mode", "MODE ROVER UAV",
        "Receiver dynamics model the driver keeps set; empty = leave alone");
    const std::string pps = param<std::string>("settings.pps", "CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0",
        "PPS output the driver keeps set (chrony needs it); empty = leave alone");
    const bool manage_length = param<bool>("settings.heading_length", true,
        "Give the receiver the measured baseline length (helps it fix the heading)");
    cfg_.apply_settings = param<bool>("settings.apply", true, "Write owned settings that differ (false: report only)");
    cfg_.persist_if_changed = param<bool>("settings.persist_if_changed", true,
        "SAVECONFIG when an owned setting changed (never for logs alone)");
    const double baseline = param<double>("baseline_m", -1.0,
        "Tape-measured ANT1-ANT2 distance from extrinsics.yaml (launch computes it); <0 = not measured");
    const double tolerance = param<double>("baseline_tolerance_m", 0.05,
        "Heading is valid only if the receiver's baseline length is within this of baseline_m");
    const bool require_baseline = param<bool>("require_baseline", true,
        "Without a measured baseline, heading is never valid (C-005)");
    const double max_sigma = param<double>("max_heading_stddev_deg", 1.0, "Heading with a larger sigma is not valid");
    const std::string time_source = param<std::string>("time_source", "auto",
        "'auto': GNSS epoch while the host clock agrees with GNSS, else mapped into host time; "
        "'gnss': always the epoch; 'receive': arrival time (debug)");
    const double threshold = param<double>("disciplined_threshold_ms", 20.0,
        "auto: host clock this far from GNSS counts as not disciplined");
    chrony_unit_ = param<int>("chrony_shm_unit", 0, "chrony SHM refclock unit fed with GNSS time; -1 = off");
    frame_id_ = param<std::string>("frame_id", "gnss_main", "Frame of fix and heading (ANT1 phase centre)");
    velocity_frame_id_ = param<std::string>("velocity_frame_id", "enu",
        "Label for ENU velocities (local east-north-up, not a TF frame)");
    stale_timeout_s_ = param<double>("stale_timeout_s", 0.5, "No data for this long = stale");
    reconnect_timeout_s_ = param<double>("reconnect_timeout_s", 3.0, "No data for this long = reconnect");
    backoff_s_ = param<double>("reconnect_backoff_s", 1.0, "Wait between connection attempts");
    rt_priority_ = param<int>("realtime_priority", 0, "SCHED_FIFO priority for the reader thread, 0 = off");
    param<double>("status_rate_hz", 5.0, "Rate of the status message");

    auto check = [](bool ok, const std::string & what) {
        if (!ok) {
          throw std::invalid_argument("um982: invalid parameter: " + what);
        }
      };
    check(um982::SerialPort::isSupportedBaud(static_cast<uint32_t>(baud)), "baud");
    check(cfg_.receiver_port.empty() || cfg_.receiver_port == "COM1" || cfg_.receiver_port == "COM2" ||
      cfg_.receiver_port == "COM3", "receiver_port");
    check(cfg_.position_rate_hz > 0 && cfg_.position_rate_hz <= 20, "rates.position_hz (0-20]");
    check(cfg_.heading_rate_hz >= 0 && cfg_.heading_rate_hz <= 20, "rates.heading_hz [0-20]");
    check(cfg_.time_rate_hz >= 0 && cfg_.time_rate_hz <= 1, "rates.time_hz [0-1]");
    check(time_source == "auto" || time_source == "gnss" || time_source == "receive", "time_source");
    check(tolerance > 0 && tolerance < 0.5, "baseline_tolerance_m");

    cfg_.baud = static_cast<uint32_t>(baud);
    cfg_.probe_bauds.clear();
    for (auto b : probe) {
      cfg_.probe_bauds.push_back(static_cast<uint32_t>(b));
    }
    cfg_.rover_mode = mode.empty() ? std::nullopt : std::optional<std::string>(mode);
    cfg_.pps = pps.empty() ? std::nullopt : std::optional<std::string>(pps);
    if (baseline > 0 && manage_length) {
      cfg_.heading_length_m = baseline;
      cfg_.heading_length_tolerance_m = tolerance;
    }
    if (baseline <= 0) {
      RCLCPP_WARN(get_logger(), "baseline_m not set (extrinsics gnss_main/gnss_aux not measured): heading "
        "will %s", require_baseline ? "never be valid" : "be valid without the baseline check");
    }
    proc_params_.baseline_m = baseline > 0 ? baseline : std::numeric_limits<double>::quiet_NaN();
    proc_params_.baseline_tolerance_m = tolerance;
    proc_params_.require_baseline = require_baseline;
    proc_params_.max_heading_sigma_deg = max_sigma;
    proc_params_.disciplined_threshold_ms = threshold;
    proc_params_.disciplined_return_ms = threshold / 2.0;
    proc_params_.time_source = time_source == "gnss" ? um982::TimeSource::kGnss :
      time_source == "receive" ? um982::TimeSource::kReceive : um982::TimeSource::kAuto;
    processor_ = um982::Processor(proc_params_);
    if (chrony_unit_ >= 0) {
      chrony_.setUnit(chrony_unit_);
    }
  }

  // ---------------------------------------------------------------- reader thread -----
  void readerLoop()
  {
    if (rt_priority_ > 0) {
      sched_param sp{};
      sp.sched_priority = rt_priority_;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        RCLCPP_WARN(get_logger(), "could not set SCHED_FIFO priority %d; continuing at normal priority", rt_priority_);
      }
    }
    um982::Um982Device device([this](um982::LogLevel level, const std::string & text) {
        switch (level) {
          case um982::LogLevel::kDebug: RCLCPP_DEBUG(get_logger(), "%s", text.c_str()); break;
          case um982::LogLevel::kInfo: RCLCPP_INFO(get_logger(), "%s", text.c_str()); break;
          case um982::LogLevel::kWarn: RCLCPP_WARN(get_logger(), "%s", text.c_str()); break;
          case um982::LogLevel::kError: RCLCPP_ERROR(get_logger(), "%s", text.c_str()); break;
        }
      });

    bool connected = false;
    auto last_data = std::chrono::steady_clock::now();
    auto last_chrony_try = std::chrono::steady_clock::now() - 1h;
    while (running_ && rclcpp::ok()) {
      if (!connected) {
        link_ = GnssStatus::LINK_CONFIGURING;
        try {
          const um982::DeviceInfo info = device.connect(cfg_);
          processor_.reset();
          {
            std::lock_guard<std::mutex> lock(mutex_);
            info_ = info;
          }
          diagnostics_.setHardwareID(info.version.model + " " + info.version.serial_number);
          RCLCPP_INFO(get_logger(), "%s firmware %s on %s (receiver port %s) at %u baud, link load %.0f%%, logs %s%s",
            info.version.model.c_str(), info.version.firmware.c_str(), cfg_.port.c_str(), info.receiver_port.c_str(),
            info.baud, 100.0 * um982::linkLoad(cfg_, info.baud), info.logs_verified ? "verified" : "NOT verified",
            info.saved ? "; settings saved to the receiver" : "");
          connected = true;
          link_ = GnssStatus::LINK_STREAMING;
          last_data = std::chrono::steady_clock::now();
        } catch (const std::exception & e) {
          link_ = GnssStatus::LINK_DISCONNECTED;
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 10000, "UM982: %s", e.what());
          device.disconnect();
          std::unique_lock<std::mutex> lock(wake_mutex_);
          wake_.wait_for(lock, std::chrono::duration<double>(backoff_s_), [this]() {return !running_;});
          continue;
        }
      }

      if (chrony_unit_ >= 0 && !chrony_.attached() &&
        std::chrono::steady_clock::now() - last_chrony_try > 10s)
      {
        last_chrony_try = std::chrono::steady_clock::now();
        const bool ok = chrony_.attach();
        {
          std::lock_guard<std::mutex> lock(mutex_);
          chrony_error_ = chrony_.error();
        }
        chrony_attached_ = ok;
        if (!ok) {
          RCLCPP_WARN_ONCE(get_logger(), "%s", chrony_.error().c_str());
        } else {
          RCLCPP_INFO(get_logger(), "feeding GNSS time to chrony (SHM unit %d)", chrony_unit_);
        }
      }

      try {
        bool got_data = false;
        device.poll(50ms, [&](um982::Frame & frame) {got_data |= handleFrame(frame, device);});
        const auto now = std::chrono::steady_clock::now();
        if (got_data) {
          last_data = now;
          link_ = GnssStatus::LINK_STREAMING;
        }
        const double silent = std::chrono::duration<double>(now - last_data).count();
        if (silent > stale_timeout_s_ && link_ == GnssStatus::LINK_STREAMING) {
          link_ = GnssStatus::LINK_STALE;
          RCLCPP_WARN(get_logger(), "UM982 data stale (%.2f s without a solution)", silent);
        }
        if (silent > reconnect_timeout_s_) {
          RCLCPP_ERROR(get_logger(), "UM982 silent for %.1f s, reconnecting", silent);
          device.disconnect();
          connected = false;
          forgetHealth();
          ++reconnects_;
        }
      } catch (const std::exception & e) {
        if (running_ && rclcpp::ok()) {
          RCLCPP_ERROR(get_logger(), "UM982 link lost: %s", e.what());
        }
        device.disconnect();
        connected = false;
        link_ = GnssStatus::LINK_DISCONNECTED;
        forgetHealth();
        ++reconnects_;
      }
    }
    device.disconnect();
  }

  void forgetHealth()
  {
    processor_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    health_ = um982::Health{};
  }

  bool handleFrame(um982::Frame & frame, const um982::Um982Device & device)
  {
    if (frame.kind != um982::Frame::Kind::kBinary) {
      return false;
    }
    const auto m = um982::decodeBinary(frame.bytes.data(), frame.bytes.size());
    if (!m) {
      return false;
    }
    const int64_t transfer = static_cast<int64_t>(
      static_cast<double>(frame.bytes.size()) * 10.0 / std::max<uint32_t>(device.port().baud(), 1) * 1e9);
    const auto out = processor_.process(*m, frame.rx_time_ns, transfer);
    publish(out);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      health_ = processor_.health();
      framer_ = device.framerStats();
      if (out.fix) {last_fix_ = out.fix;}
    }
    return out.fix.has_value() || out.heading.has_value();
  }

  void publish(const um982::Processor::Output & out)
  {
    if (out.fix) {
      const auto & s = *out.fix;
      auto fix = std::make_unique<NavSatFix>();
      fix->header.stamp = toStamp(s.stamp_ns);
      fix->header.frame_id = frame_id_;
      fix->status.status = navSatStatus(s);
      fix->status.service = navSatService(s);
      fix->latitude = s.latitude_deg;
      fix->longitude = s.longitude_deg;
      fix->altitude = s.altitude_ellipsoid_m;
      if (s.has_fix) {
        fix->position_covariance_type = NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;
        for (int i = 0; i < 3; ++i) {
          fix->position_covariance[i * 4] = s.sigma_enu_m[i] * s.sigma_enu_m[i];
        }
      } else {
        fix->position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
      }
      fix_pub_->publish(std::move(fix));
      ++fix_count_;
    }
    if (out.velocity && out.velocity->valid) {
      const auto & s = *out.velocity;
      auto vel = std::make_unique<geometry_msgs::msg::TwistWithCovarianceStamped>();
      vel->header.stamp = toStamp(s.stamp_ns);
      vel->header.frame_id = velocity_frame_id_;
      vel->twist.twist.linear.x = s.velocity_enu_mps[0];
      vel->twist.twist.linear.y = s.velocity_enu_mps[1];
      vel->twist.twist.linear.z = s.velocity_enu_mps[2];
      const double h = std::isfinite(s.horizontal_sigma_mps) && s.horizontal_sigma_mps > 0 ? s.horizontal_sigma_mps : 1e3;
      const double v = std::isfinite(s.vertical_sigma_mps) && s.vertical_sigma_mps > 0 ? s.vertical_sigma_mps : 1e3;
      vel->twist.covariance[0] = h * h;
      vel->twist.covariance[7] = h * h;
      vel->twist.covariance[14] = v * v;
      for (int i = 3; i < 6; ++i) {
        vel->twist.covariance[i * 7] = 1e6;  // angular part not measured
      }
      vel_pub_->publish(std::move(vel));
    }
    if (out.heading) {
      const auto & s = *out.heading;
      auto msg = std::make_unique<GnssHeading>();
      msg->header.stamp = toStamp(s.stamp_ns);
      msg->header.frame_id = frame_id_;
      msg->heading = s.heading_rad;
      msg->yaw_enu = s.yaw_enu_rad;
      msg->pitch = s.pitch_rad;
      msg->heading_stddev = static_cast<float>(s.heading_sigma_rad);
      msg->pitch_stddev = static_cast<float>(s.pitch_sigma_rad);
      msg->baseline_length_m = static_cast<float>(s.baseline_m);
      msg->baseline_expected_m = static_cast<float>(s.baseline_expected_m);
      msg->solution_status = static_cast<uint8_t>(s.sol_status);
      msg->solution_type = static_cast<uint8_t>(s.pos_type);
      msg->num_sats_tracked = s.num_sats_tracked;
      msg->num_sats_used = s.num_sats_used;
      msg->valid = s.valid;
      msg->invalid_reason = s.invalid_reason;
      heading_pub_->publish(std::move(msg));
      ++heading_count_;
    }
    if (out.time) {
      auto t = std::make_unique<sensor_msgs::msg::TimeReference>();
      t->header.stamp = toStamp(out.time->host_ns);
      t->header.frame_id = frame_id_;
      t->time_ref = toStamp(out.time->gnss_utc_ns);
      t->source = "um982";
      time_pub_->publish(std::move(t));
      if (chrony_.attached()) {
        time_feed_ok_ = chrony_.write(out.time->host_ns, out.time->gnss_utc_ns);
        chrony_samples_ = chrony_.samples();
      }
    }
  }

  // ---------------------------------------------------------------- status ------------
  void publishStatus()
  {
    const auto now_steady = std::chrono::steady_clock::now();
    const uint64_t fixes = fix_count_.load();
    const uint64_t headings = heading_count_.load();
    if (last_rate_time_.time_since_epoch().count() != 0) {
      const double dt = std::chrono::duration<double>(now_steady - last_rate_time_).count();
      if (dt > 0) {
        fix_rate_hz_ = static_cast<float>(double(fixes - last_fix_count_) / dt);
        heading_rate_hz_ = static_cast<float>(double(headings - last_heading_count_) / dt);
      }
    }
    last_rate_time_ = now_steady;
    last_fix_count_ = fixes;
    last_heading_count_ = headings;

    const float nan = std::numeric_limits<float>::quiet_NaN();
    GnssStatus msg;
    msg.header.stamp = now();
    msg.header.frame_id = frame_id_;
    msg.link = link_.load();
    msg.reconnects = reconnects_.load();
    msg.position_rate_hz = fix_rate_hz_.load();
    msg.heading_rate_hz = heading_rate_hz_.load();
    msg.time_feed_ok = time_feed_ok_.load() && chrony_attached_.load();
    std::lock_guard<std::mutex> lock(mutex_);
    msg.model = info_.version.model;
    msg.firmware = info_.version.firmware;
    msg.serial_number = info_.version.serial_number;
    msg.receiver_port = info_.receiver_port;
    msg.latitude_stddev_m = msg.longitude_stddev_m = msg.height_stddev_m = nan;
    msg.horizontal_speed_stddev_mps = msg.differential_age_s = nan;
    if (health_.nav) {
      const auto & n = *health_.nav;
      msg.position_status = static_cast<uint8_t>(n.pos_status);
      msg.position_type = static_cast<uint8_t>(n.pos_type);
      msg.velocity_type = static_cast<uint8_t>(n.vel_type);
      msg.num_sats_tracked = n.num_sats_tracked;
      msg.num_sats_used = n.num_sats_used;
      msg.latitude_stddev_m = n.latitude_sigma_m;
      msg.longitude_stddev_m = n.longitude_sigma_m;
      msg.height_stddev_m = n.height_sigma_m;
      msg.horizontal_speed_stddev_mps = n.horizontal_speed_sigma_mps;
      msg.differential_age_s = n.differential_age_s;
    }
    msg.baseline_length_m = msg.heading_stddev_deg = nan;
    if (health_.heading) {
      const auto & h = *health_.heading;
      msg.heading_status = static_cast<uint8_t>(h.sol_status);
      msg.heading_type = static_cast<uint8_t>(h.pos_type);
      msg.baseline_length_m = h.baseline_length_m;
      msg.heading_stddev_deg = h.heading_sigma_deg;
    }
    msg.baseline_expected_m = static_cast<float>(proc_params_.baseline_m);
    msg.heading_valid = health_.heading_valid;
    msg.heading_invalid_reason = health_.heading_reason;
    msg.time_fine = health_.time_usable;
    msg.leap_seconds_valid = health_.leap_valid;
    msg.leap_seconds = static_cast<int16_t>(health_.leap_seconds);
    msg.host_minus_gnss_ms = health_.host_minus_gnss_ms;
    msg.transport_latency_ms = static_cast<float>(health_.latency_ms);
    msg.stamps_at_gnss_epoch = health_.stamps_at_gnss_epoch;
    msg.crc_errors = framer_.crc_errors;
    msg.discarded_bytes = framer_.discarded_bytes;
    msg.duplicate_epochs = static_cast<uint32_t>(health_.duplicates);
    status_pub_->publish(msg);
  }

  void diagnoseLink(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    const uint8_t link = link_.load();
    std::lock_guard<std::mutex> lock(mutex_);
    if (link == GnssStatus::LINK_STREAMING) {
      const double rate = fix_rate_hz_.load();
      if (rate < 0.9 * cfg_.position_rate_hz) {
        stat.summaryf(DiagnosticStatus::WARN, "position rate %.1f Hz, expected %.0f", rate, cfg_.position_rate_hz);
      } else {
        stat.summary(DiagnosticStatus::OK, "streaming");
      }
    } else if (link == GnssStatus::LINK_STALE) {
      stat.summary(DiagnosticStatus::ERROR, "connected but no data");
    } else {
      stat.summary(DiagnosticStatus::ERROR, linkName(link));
    }
    stat.add("port", cfg_.port);
    stat.add("receiver port", info_.receiver_port);
    stat.add("baud", info_.baud);
    stat.add("model", info_.version.model);
    stat.add("firmware", info_.version.firmware);
    stat.add("authorization", info_.version.authorization);
    stat.add("logs verified", info_.logs_verified ? "yes" : "no");
    stat.add("position rate (Hz)", fmt("%.1f", fix_rate_hz_.load()));
    stat.add("heading rate (Hz)", fmt("%.1f", heading_rate_hz_.load()));
    stat.add("CRC errors", framer_.crc_errors);
    stat.add("discarded bytes", framer_.discarded_bytes);
    stat.add("reconnects", reconnects_.load());
    for (const auto & u : info_.unverifiable) {
      stat.add("setting not verifiable", u);
    }
    if (!info_.logs_verified && link == GnssStatus::LINK_STREAMING) {
      stat.mergeSummary(DiagnosticStatus::WARN, "log list not verified");
    }
  }

  void diagnosePosition(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!health_.nav) {
      stat.summary(DiagnosticStatus::STALE, "no position solution yet");
      return;
    }
    const auto & n = *health_.nav;
    if (!last_fix_ || !last_fix_->has_fix) {
      stat.summaryf(DiagnosticStatus::WARN, "no fix (%s): antennas need sky view", um982::solStatusName(n.pos_status));
    } else {
      stat.summaryf(DiagnosticStatus::OK, "%s, %u satellites", um982::posTypeName(n.pos_type), n.num_sats_used);
    }
    stat.add("position type", um982::posTypeName(n.pos_type));
    stat.add("satellites used / tracked", std::to_string(n.num_sats_used) + " / " + std::to_string(n.num_sats_tracked));
    stat.add("sigma east / north / up (m)", fmt("%.2f", n.longitude_sigma_m) + " / " + fmt("%.2f", n.latitude_sigma_m) +
      " / " + fmt("%.2f", n.height_sigma_m));
    stat.add("velocity type", um982::posTypeName(n.vel_type));
    stat.add("speed sigma (m/s)", fmt("%.3f", n.horizontal_speed_sigma_mps));
    stat.add("differential age (s)", fmt("%.1f", n.differential_age_s));
  }

  void diagnoseHeading(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!health_.heading) {
      stat.summary(DiagnosticStatus::STALE, "no heading solution yet");
      return;
    }
    const auto & h = *health_.heading;
    if (health_.heading_valid) {
      stat.summaryf(DiagnosticStatus::OK, "NARROW_INT, baseline %.3f m", h.baseline_length_m);
    } else {
      stat.summary(DiagnosticStatus::WARN, "heading not valid: " + health_.heading_reason);
    }
    stat.add("type", um982::posTypeName(h.pos_type));
    stat.add("heading (deg)", fmt("%.2f", h.heading_deg));
    stat.add("heading sigma (deg)", fmt("%.3f", h.heading_sigma_deg));
    stat.add("pitch (deg)", fmt("%.2f", h.pitch_deg));
    stat.add("baseline reported (m)", fmt("%.3f", h.baseline_length_m));
    stat.add("baseline measured (m)", fmt("%.3f", proc_params_.baseline_m));
    stat.add("satellites used", static_cast<int>(h.num_sats_used));
  }

  void diagnoseTiming(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const double off = health_.host_minus_gnss_ms;
    if (!health_.time_usable) {
      stat.summaryf(DiagnosticStatus::WARN, "receiver time %s week %u (not GNSS time yet): "
        "stamping with arrival time", um982::timeStatusText(health_.time_status).c_str(), health_.week);
    } else if (std::isnan(off)) {
      stat.summary(DiagnosticStatus::WARN, "measuring host clock vs GNSS");
    } else if (!health_.stamps_at_gnss_epoch) {
      stat.summaryf(DiagnosticStatus::WARN, "host clock %+.1f ms off GNSS (chrony + PPS not locked): "
        "epochs mapped into host time", off);
    } else if (std::abs(off) > 5.0) {
      stat.summaryf(DiagnosticStatus::WARN, "host clock %+.1f ms off GNSS", off);
    } else {
      stat.summary(DiagnosticStatus::OK, "stamped at the GNSS epoch, host clock disciplined");
    }
    stat.add("time status", um982::timeStatusText(health_.time_status) + ", week " + std::to_string(health_.week));
    stat.add("leap seconds", std::to_string(health_.leap_seconds) + (health_.leap_valid ? " (almanac)" : " (default)"));
    stat.add("host minus GNSS (ms)", std::isnan(off) ? std::string("unknown") : fmt("%+.2f", off));
    stat.add("arrival after epoch (ms)", fmt("%.1f", health_.latency_ms));
    stat.add("duplicate epochs", health_.duplicates);
    stat.add("chrony feed", chrony_unit_ < 0 ? std::string("off") :
      chrony_attached_.load() ? "SHM " + std::to_string(chrony_unit_) + ", " +
      std::to_string(chrony_samples_.load()) + " samples" : chrony_error_);
  }

  // ---------------------------------------------------------------- members -----------
  um982::DeviceConfig cfg_;
  um982::Processor::Params proc_params_;
  um982::Processor processor_;
  std::string frame_id_, velocity_frame_id_;
  double stale_timeout_s_{0.5}, reconnect_timeout_s_{3.0}, backoff_s_{1.0};
  int rt_priority_{0};
  int chrony_unit_{0};

  rclcpp::Publisher<NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr vel_pub_;
  rclcpp::Publisher<GnssHeading>::SharedPtr heading_pub_;
  rclcpp::Publisher<sensor_msgs::msg::TimeReference>::SharedPtr time_pub_;
  rclcpp::Publisher<GnssStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  diagnostic_updater::Updater diagnostics_;
  um982::ChronyShm chrony_;   // reader thread only

  std::thread reader_;
  std::atomic<bool> running_{true};
  std::mutex wake_mutex_;
  std::condition_variable wake_;
  std::atomic<uint8_t> link_{GnssStatus::LINK_DISCONNECTED};
  std::atomic<uint32_t> reconnects_{0};
  std::atomic<uint64_t> fix_count_{0}, heading_count_{0};
  std::atomic<float> fix_rate_hz_{0.0f}, heading_rate_hz_{0.0f};
  std::atomic<bool> time_feed_ok_{false};
  std::atomic<bool> chrony_attached_{false};
  std::atomic<uint64_t> chrony_samples_{0};

  // Shared between the reader thread and the executor (guarded by mutex_).
  std::mutex mutex_;
  um982::DeviceInfo info_;
  um982::Health health_;
  um982::FramerStats framer_;
  std::optional<um982::FixSample> last_fix_;
  std::string chrony_error_{"not tried yet"};

  // Executor-thread only.
  std::chrono::steady_clock::time_point last_rate_time_{};
  uint64_t last_fix_count_{0}, last_heading_count_{0};
};

}  // namespace asv

RCLCPP_COMPONENTS_REGISTER_NODE(asv::Um982Driver)
