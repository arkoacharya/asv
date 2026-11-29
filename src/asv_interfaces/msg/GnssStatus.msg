# Health of a GNSS receiver (UM982), for the localization monitor and supervisor.
# Published at a few Hz. Human-readable detail also goes to /diagnostics.

std_msgs/Header header

# Link state (same values as InertialStatus)
uint8 LINK_DISCONNECTED = 0
uint8 LINK_CONFIGURING = 1
uint8 LINK_STREAMING = 2
uint8 LINK_STALE = 3          # connected but no data for longer than the stale timeout
uint8 link

# Position solution (Unicore enums, as in GnssHeading)
uint8 position_status         # SOL_* (0 = computed)
uint8 position_type           # TYPE_* (16 single, 17 pseudorange differential, 50 RTK fixed, ...)
uint8 velocity_type           # 8 = Doppler velocity
uint8 num_sats_tracked
uint8 num_sats_used
float32 latitude_stddev_m     # 1 sigma from the receiver; NaN if unknown
float32 longitude_stddev_m
float32 height_stddev_m
float32 horizontal_speed_stddev_mps
float32 differential_age_s    # 0 = no corrections used

# Heading solution
uint8 heading_status
uint8 heading_type            # 50 = NARROW_INT (the only type we use)
bool heading_valid
float32 baseline_length_m     # latest reported by the receiver
float32 baseline_expected_m
float32 heading_stddev_deg
string heading_invalid_reason

# Rates of the solutions actually received (Hz, over the last few seconds)
float32 position_rate_hz
float32 heading_rate_hz

# Time
bool time_fine                # receiver time status FINE: epochs are GNSS time
bool leap_seconds_valid       # leap seconds from the almanac, not a default
int16 leap_seconds
float64 host_minus_gnss_ms    # host clock minus GNSS time (lower envelope of arrivals); NaN if unknown
float32 transport_latency_ms  # typical arrival delay after the epoch (output delay + serial + USB)
bool stamps_at_gnss_epoch     # true: stamps are exact GNSS epochs (host clock disciplined);
                              # false: epochs mapped into host time (host clock not disciplined)
bool time_feed_ok             # coarse GNSS time is being handed to chrony

# Link quality
uint64 crc_errors
uint64 discarded_bytes
uint32 reconnects
uint32 duplicate_epochs       # solutions dropped because their epoch was already published

# Identity
string model                  # e.g. UM982
string firmware
string serial_number
string receiver_port          # COM1/COM2/COM3: the receiver port this driver talks to
