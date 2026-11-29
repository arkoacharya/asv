// Decodes validated binary frames (Framer output) into plain structs. Field layouts from the
// N4 reference manual (BESTNAV table 7-82, UNIHEADING table 7-115, RECTIME table 7-114); the
// BESTNAV and RECTIME layouts were also checked against real UM98x captures.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include "um982_driver/protocol.hpp"

namespace um982
{

/// BESTNAV (2118): best position and Doppler velocity from the master antenna.
struct BestNav
{
  uint32_t pos_status{0};       ///< SolStatus
  uint32_t pos_type{0};         ///< PosType
  double latitude_deg{0};
  double longitude_deg{0};
  double height_msl_m{0};       ///< above mean sea level (geoid), NOT the ellipsoid
  float undulation_m{0};        ///< geoid above ellipsoid: ellipsoidal height = msl + undulation
  uint32_t datum_id{0};
  float latitude_sigma_m{0};
  float longitude_sigma_m{0};
  float height_sigma_m{0};
  std::string station_id;
  float differential_age_s{0};
  float solution_age_s{0};
  uint8_t num_sats_tracked{0};
  uint8_t num_sats_used{0};
  uint8_t ext_sol_status{0};
  uint8_t gal_bds3_mask{0};
  uint8_t gps_glo_bds2_mask{0};
  uint32_t vel_status{0};
  uint32_t vel_type{0};         ///< 8 = DOPPLER_VELOCITY
  float velocity_latency_s{0};  ///< subtract from the epoch to get the velocity's own time
  float velocity_age_s{0};
  double horizontal_speed_mps{0};
  double track_over_ground_deg{0};  ///< true north, clockwise
  double vertical_speed_mps{0};     ///< up positive
  float vertical_speed_sigma_mps{0};
  float horizontal_speed_sigma_mps{0};
};

/// UNIHEADING (972): dual-antenna heading of the ANT1 -> ANT2 baseline.
struct UniHeading
{
  uint32_t sol_status{0};
  uint32_t pos_type{0};         ///< NARROW_INT (50) is the only type we trust (C-005)
  float baseline_length_m{0};
  float heading_deg{0};         ///< true north, clockwise, [0, 360)
  float pitch_deg{0};
  float heading_sigma_deg{0};
  float pitch_sigma_deg{0};
  std::string station_id;
  uint8_t num_sats_tracked{0};
  uint8_t num_sats_used{0};
  uint8_t num_obs{0};           ///< satellites above the elevation mask
  uint8_t num_multi{0};         ///< ... with L2 as well
  uint8_t ext_sol_status{0};
  uint8_t gal_bds3_mask{0};
  uint8_t gps_glo_bds2_mask{0};
};

/// RECTIME (102): receiver clock and UTC offset (leap seconds) status.
struct RecTime
{
  uint32_t clock_status{0};     ///< 0 VALID, 3 INVALID
  double clock_offset_s{0};
  double clock_offset_sigma_s{0};
  double utc_offset_s{0};       ///< UTC = GPST + utc_offset (e.g. -18)
  uint32_t utc_year{0};
  uint8_t utc_month{0}, utc_day{0}, utc_hour{0}, utc_minute{0};
  uint32_t utc_ms{0};
  uint32_t utc_status{0};       ///< 0 INVALID, 1 VALID, 2 WARNING (leap seconds from a default)
};

using Payload = std::variant<BestNav, UniHeading, RecTime>;

struct Message
{
  Header header;
  Payload payload;
};

/// Decode a complete, CRC-checked binary frame. Returns nullopt for IDs we do not decode or
/// for a payload that is too short.
std::optional<Message> decodeBinary(const uint8_t * frame, std::size_t length);

/// Serialize helpers used by the tests and the simulator's C++ twin (little endian).
void putBestNav(const BestNav & m, uint8_t * payload);        ///< 120 bytes
void putUniHeading(const UniHeading & m, uint8_t * payload);  ///< 44 bytes
void putRecTime(const RecTime & m, uint8_t * payload);        ///< 44 bytes

}  // namespace um982
