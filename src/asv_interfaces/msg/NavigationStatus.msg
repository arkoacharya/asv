# The boat's position and heading in latitude/longitude, and which sensors they come from (T-301).
# /localization/navigation, 5 Hz and on every change of source. The same solution in metres for
# control and guidance is /odometry/local; nothing downstream reads a sensor directly.
std_msgs/Header header        # frame_id "odom": origin at the datum, x east, y north

uint8 OK = 0
uint8 DEGRADED = 1            # in use, but on a fallback, a WEAK source, or sources disagree: `message`
uint8 LOST = 2                # no position or no heading: /odometry/local is silent
uint8 level
string message

# In use now ("" = none) and what the parameters ask for
string position_source
string heading_source
string position_selected
string heading_selected
bool position_fallback        # in use is not what was selected (or nothing is in use)
bool heading_fallback

# The solution. NaN while position_ok / heading_ok is false
bool position_ok              # true also while coasting on the IMU for a moment after a source is lost
bool heading_ok
float64 latitude_deg          # of base_link
float64 longitude_deg
float32 position_stddev_m     # as the source in use reports it (absolute accuracy)
float32 heading_deg           # bow, true north, clockwise (for people and the map; yaw is in /odometry/local)
float32 heading_stddev_deg    # NaN if the source gives none
float32 speed_mps             # over ground
float32 course_deg            # over ground; NaN when almost still

# Between the two sources, NaN unless both are usable
float32 position_difference_m
float32 heading_difference_deg

NavigationSource[] position_sources
NavigationSource[] heading_sources
