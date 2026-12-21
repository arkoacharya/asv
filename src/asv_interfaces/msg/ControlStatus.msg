# What the DP controller is doing (/control/status, 10 Hz). v1 contract (T-008).
std_msgs/Header header
string mode                   # IDLE | HOLD | TRACK | SHADOW (outputs logged, not sent)
string reference_source       # Reference.source being followed
float32 position_error_m      # |pose error| in odom
float32 heading_error_rad
geometry_msgs/Vector3 disturbance  # estimated external force/moment [N, N, N m], body frame
float32 thrust_used           # 0..1 of the allocator's limit
bool saturated
bool reference_stale          # no fresh Reference: holding the last pose
