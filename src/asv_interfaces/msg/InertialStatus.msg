# Health of an inertial/GNSS unit (VN-200), for the localization monitor and supervisor.
# Published at a few Hz. Human-readable detail also goes to /diagnostics.

std_msgs/Header header

# Link state
uint8 LINK_DISCONNECTED = 0
uint8 LINK_CONFIGURING = 1
uint8 LINK_STREAMING = 2
uint8 LINK_STALE = 3          # connected but no data for longer than the stale timeout
uint8 link

# INS filter mode (VectorNav InsStatus bits 0-1)
uint8 INS_NOT_TRACKING = 0
uint8 INS_ALIGNING = 1        # running, heading not yet converged
uint8 INS_TRACKING = 2
uint8 INS_GNSS_LOST = 3       # GNSS lost for more than 45 s, dead reckoning
uint8 ins_mode
bool ins_gnss_fix
bool imu_error
bool mag_pres_error
bool gnss_error
bool filter_time_error

# The unit's own GNSS receiver
uint8 gnss_fix_type           # 0 none, 1 time only, 2 2D, 3 3D
uint8 gnss_num_sats
bool gnss_time_valid

# 1-sigma uncertainties reported by the unit (NaN if not available)
float32 roll_stddev_deg
float32 pitch_stddev_deg
float32 yaw_stddev_deg
float32 position_stddev_m
float32 velocity_stddev_mps

float32 temperature_c

# Data quality as seen by the driver
float32 imu_rate_hz
float32 gravity_angle_deg     # ~0 when frame conventions and mounting are right
float32 clock_error_ppm       # unit crystal error relative to the host clock
float32 latency_jitter_ms     # transport jitter removed by device-clock timestamping
float64 host_minus_gnss_ms    # host clock minus GNSS time; NaN if unknown. Large = chrony/PPS not locked
uint64 crc_errors
uint32 reconnects

string serial_number
