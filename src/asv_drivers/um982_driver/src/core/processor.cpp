#include "um982_driver/processor.hpp"

#include <cmath>
#include <cstdio>

namespace um982
{
namespace
{
constexpr double kDegToRad = M_PI / 180.0;

double wrapTwoPi(double a)
{
  a = std::fmod(a, 2.0 * M_PI);
  return a < 0 ? a + 2.0 * M_PI : a;
}

double wrapPi(double a)
{
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0) {a += 2.0 * M_PI;}
  return a - M_PI;  // (-pi, pi]
}

uint64_t epochKey(const Header & h)
{
  return static_cast<uint64_t>(h.week) * 604800000ULL + h.ms_of_week;
}

std::string fmt(const char * f, double a, double b = 0, double c = 0)
{
  char buf[160];
  std::snprintf(buf, sizeof(buf), f, a, b, c);
  return buf;
}
}  // namespace

int64_t gpsToUnixNs(uint16_t week, uint32_t ms_of_week, int leap_seconds)
{
  const int64_t s = kGpsEpochUnixS + static_cast<int64_t>(week) * kSecondsPerWeek - leap_seconds;
  return s * 1'000'000'000LL + static_cast<int64_t>(ms_of_week) * 1'000'000LL;
}

Processor::Processor(const Params & params)
: params_(params), clock_(params.clock)
{
}

void Processor::reset()
{
  clock_.reset();
  health_ = Health{};
  mapped_ = false;
  last_nav_epoch_ = 0;
  last_heading_epoch_ = 0;
}

int Processor::leapSeconds(const Header & h)
{
  if (health_.rectime && health_.rectime->utc_status == 1) {
    health_.leap_valid = true;
    return static_cast<int>(std::lround(-health_.rectime->utc_offset_s));
  }
  health_.leap_valid = false;
  return h.leap_seconds > 0 ? h.leap_seconds : params_.default_leap_seconds;
}

int64_t Processor::stampFor(int64_t epoch_ns, int64_t rx_ns, int64_t transfer_ns, int64_t fixed_delay_ns,
  bool time_fine)
{
  if (params_.time_source == TimeSource::kReceive || !time_fine) {
    health_.stamps_at_gnss_epoch = false;
    return rx_ns - transfer_ns;
  }
  if (params_.time_source == TimeSource::kGnss) {
    health_.stamps_at_gnss_epoch = true;
    return epoch_ns;
  }
  // Auto.
  const int64_t offset = clock_.ready() ? clock_.hostMinusGnssNs() :
    (rx_ns - epoch_ns - fixed_delay_ns);
  const double off_ms = std::abs(static_cast<double>(offset)) * 1e-6;
  if (mapped_ && off_ms < params_.disciplined_return_ms) {
    mapped_ = false;
  } else if (!mapped_ && off_ms > params_.disciplined_threshold_ms) {
    mapped_ = true;
  }
  health_.stamps_at_gnss_epoch = !mapped_;
  return mapped_ ? epoch_ns + offset : epoch_ns;
}

bool Processor::headingValid(const UniHeading & h, bool time_fine, const Params & p, std::string & reason)
{
  if (h.sol_status != static_cast<uint32_t>(SolStatus::kComputed)) {
    reason = std::string("no heading solution (") + solStatusName(h.sol_status) + ")";
    return false;
  }
  if (h.pos_type != static_cast<uint32_t>(PosType::kNarrowInt)) {
    reason = std::string("heading type ") + posTypeName(h.pos_type) + ", needs NARROW_INT";
    return false;
  }
  if (!std::isfinite(h.heading_deg) || !std::isfinite(h.baseline_length_m)) {
    reason = "heading or baseline not finite";
    return false;
  }
  if (std::isnan(p.baseline_m)) {
    if (p.require_baseline) {
      reason = "baseline length not configured (extrinsics gnss_main/gnss_aux)";
      return false;
    }
  } else if (std::abs(h.baseline_length_m - p.baseline_m) > p.baseline_tolerance_m) {
    reason = fmt("baseline %.3f m, measured %.3f +/- %.3f m: antennas moved, swapped cable or wrong extrinsics",
        h.baseline_length_m, p.baseline_m, p.baseline_tolerance_m);
    return false;
  }
  if (std::isfinite(h.heading_sigma_deg) && h.heading_sigma_deg > p.max_heading_sigma_deg) {
    reason = fmt("heading sigma %.2f deg > %.2f", h.heading_sigma_deg, p.max_heading_sigma_deg);
    return false;
  }
  if (!time_fine) {
    reason = "receiver time not FINE";
    return false;
  }
  reason.clear();
  return true;
}

Processor::Output Processor::process(const Message & m, int64_t rx_time_ns, int64_t transfer_ns)
{
  Output out;
  const Header & h = m.header;
  const bool time_fine = h.epochUsable();
  health_.time_status = h.time_status;
  health_.week = h.week;
  health_.time_usable = time_fine;

  if (const auto * rt = std::get_if<RecTime>(&m.payload)) {
    health_.rectime = *rt;
    ++health_.rectime_count;
  }
  const int leap = leapSeconds(h);
  health_.leap_seconds = leap;
  const int64_t epoch_ns = gpsToUnixNs(h.week, h.ms_of_week, leap);
  const int64_t fixed_delay_ns = static_cast<int64_t>(h.output_delay_ms) * 1'000'000LL + transfer_ns;
  if (time_fine) {
    clock_.update(rx_time_ns, epoch_ns, fixed_delay_ns);
  }
  if (clock_.ready()) {
    health_.host_minus_gnss_ms = static_cast<double>(clock_.hostMinusGnssNs()) * 1e-6;
    health_.latency_ms = clock_.typicalLatencyNs() * 1e-6;
  }
  const int64_t stamp = stampFor(epoch_ns, rx_time_ns, transfer_ns, fixed_delay_ns, time_fine);

  if (const auto * nav = std::get_if<BestNav>(&m.payload)) {
    const uint64_t key = epochKey(h);
    if (time_fine && key <= last_nav_epoch_) {
      ++health_.duplicates;
      return out;
    }
    if (time_fine) {last_nav_epoch_ = key;}
    health_.nav = *nav;
    ++health_.nav_count;

    FixSample f;
    f.stamp_ns = stamp;
    f.epoch_unix_ns = epoch_ns;
    f.pos_status = nav->pos_status;
    f.pos_type = nav->pos_type;
    f.has_fix = nav->pos_status == static_cast<uint32_t>(SolStatus::kComputed) &&
      nav->pos_type != static_cast<uint32_t>(PosType::kNone) && time_fine;
    f.latitude_deg = nav->latitude_deg;
    f.longitude_deg = nav->longitude_deg;
    f.altitude_ellipsoid_m = nav->height_msl_m + static_cast<double>(nav->undulation_m);
    f.sigma_enu_m = {nav->longitude_sigma_m, nav->latitude_sigma_m, nav->height_sigma_m};
    f.num_sats_tracked = nav->num_sats_tracked;
    f.num_sats_used = nav->num_sats_used;
    f.differential_age_s = nav->differential_age_s;
    f.gal_bds3_mask = nav->gal_bds3_mask;
    f.gps_glo_bds2_mask = nav->gps_glo_bds2_mask;
    out.fix = f;

    VelocitySample v;
    v.vel_type = nav->vel_type;
    v.valid = nav->vel_status == static_cast<uint32_t>(SolStatus::kComputed) &&
      nav->vel_type != static_cast<uint32_t>(PosType::kNone) && time_fine;
    const double trk = nav->track_over_ground_deg * kDegToRad;
    v.velocity_enu_mps = {nav->horizontal_speed_mps * std::sin(trk),
      nav->horizontal_speed_mps * std::cos(trk), nav->vertical_speed_mps};
    v.horizontal_sigma_mps = nav->horizontal_speed_sigma_mps;
    v.vertical_sigma_mps = nav->vertical_speed_sigma_mps;
    const double lat = std::isfinite(nav->velocity_latency_s) ? nav->velocity_latency_s : 0.0;
    v.stamp_ns = stamp - static_cast<int64_t>(std::llround(lat * 1e9));
    out.velocity = v;

    if (time_fine && h.ms_of_week % 1000 == 0) {
      TimeSample t;
      t.gnss_utc_ns = epoch_ns;
      t.host_ns = clock_.ready() ? epoch_ns + clock_.hostMinusGnssNs() : rx_time_ns - transfer_ns;
      out.time = t;
    }
  } else if (const auto * hd = std::get_if<UniHeading>(&m.payload)) {
    const uint64_t key = epochKey(h);
    if (time_fine && key <= last_heading_epoch_) {
      ++health_.duplicates;
      return out;
    }
    if (time_fine) {last_heading_epoch_ = key;}
    health_.heading = *hd;
    ++health_.heading_count;

    HeadingSample s;
    s.stamp_ns = stamp;
    s.heading_rad = wrapTwoPi(static_cast<double>(hd->heading_deg) * kDegToRad);
    s.yaw_enu_rad = wrapPi(M_PI / 2.0 - s.heading_rad);
    s.pitch_rad = static_cast<double>(hd->pitch_deg) * kDegToRad;
    s.heading_sigma_rad = static_cast<double>(hd->heading_sigma_deg) * kDegToRad;
    s.pitch_sigma_rad = static_cast<double>(hd->pitch_sigma_deg) * kDegToRad;
    s.baseline_m = hd->baseline_length_m;
    s.baseline_expected_m = params_.baseline_m;
    s.sol_status = hd->sol_status;
    s.pos_type = hd->pos_type;
    s.num_sats_tracked = hd->num_sats_tracked;
    s.num_sats_used = hd->num_sats_used;
    s.valid = headingValid(*hd, time_fine, params_, s.invalid_reason);
    health_.heading_valid = s.valid;
    health_.heading_reason = s.invalid_reason;
    out.heading = s;
  }
  return out;
}

}  // namespace um982
