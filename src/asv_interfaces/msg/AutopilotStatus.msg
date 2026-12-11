# Health of the Pixhawk link (MAVROS), from pixhawk_monitor at 1 Hz (T-105).
# Human-readable detail also goes to /diagnostics ("pixhawk_monitor: ...").

std_msgs/Header header

# Link state (same values as InertialStatus / GnssStatus)
uint8 LINK_DISCONNECTED = 0
uint8 LINK_CONFIGURING = 1    # heartbeats arrive, message rates not yet as planned
uint8 LINK_STREAMING = 2
uint8 LINK_STALE = 3          # MAVROS runs but the Pixhawk went silent
uint8 link

uint8 LEVEL_OK = 0
uint8 LEVEL_WARN = 1
uint8 LEVEL_ERROR = 2
uint8 level
string message

# Vehicle (from the HEARTBEAT, through /mavros/state)
bool connected
bool armed
string mode                   # ArduPilot Rover mode name (MANUAL, HOLD, ...)
string system_status          # MAV_STATE name
float32 heartbeat_age_s       # NaN before the first heartbeat

# Link quality
float32 round_trip_ms         # TIMESYNC round trip (MAVROS); NaN if unknown
uint64 packets_received       # MAVROS router, FCU endpoint
uint64 packets_dropped        # sequence gaps seen by MAVROS
float32 loss_percent          # over the last ~30 s; NaN if unknown
uint32 reconnects
uint32 interval_requests      # SET_MESSAGE_INTERVAL requests sent (rates are owned by the Jetson)

# Pilot side
bool rc_receiver_present      # RC_CHANNELS reports channels (a receiver is bound and seen)
int8 OVERRIDE_SWITCH_UNKNOWN = -1
int8 OVERRIDE_SWITCH_LOW = 0      # Jetson overrides disabled (and cleared) by the pilot
int8 OVERRIDE_SWITCH_MIDDLE = 1   # no change
int8 OVERRIDE_SWITCH_HIGH = 2     # Jetson overrides allowed
int8 override_switch

float32 battery_voltage       # NaN if unknown

# One entry per planned message, measured on its MAVROS topic
asv_interfaces/StreamStatus[] streams
