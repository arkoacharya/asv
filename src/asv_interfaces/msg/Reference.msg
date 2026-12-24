# Motion reference from guidance (asv_guidance) to the DP controller (asv_control), in the
# odom frame (C-008: the controller never sees map coordinates). 50 Hz while a motion
# feature is active. v1 contract (T-008); fields added compatibly, never renamed.

std_msgs/Header header        # frame_id must be "odom"
geometry_msgs/Pose2D pose     # x, y [m], theta = ENU yaw [rad]
geometry_msgs/Twist velocity  # body-frame (FLU) feed-forward: linear.x/y [m/s], angular.z [rad/s]
geometry_msgs/Accel accel     # body-frame feed-forward [m/s^2, rad/s^2]

uint8 HEADING_HOLD = 0        # hold pose.theta
uint8 HEADING_ALONG_PATH = 1  # face the velocity (transit: camera sees where we go)
uint8 HEADING_AT_POINT = 2    # face `look_at` (orbit bow-on, slip scan)
uint8 HEADING_FREE = 3        # weathervane: controller chooses least thrust (F-07)
uint8 HEADING_LOCKED = 4      # hold pose.theta with the lock profile (stiff + integral, F-41):
                              # guidance sets it on a long straight leg or a settled hold
uint8 heading_mode
geometry_msgs/Point look_at   # odom frame, for HEADING_AT_POINT

uint8 POSITION_HOLD = 0       # pull to pose.x/y (velocity feed-forward allowed): hold or track
uint8 POSITION_TRACK = 1      # same law, set while following a path (status and logs tell them apart)
uint8 POSITION_FREE = 2       # no translation control: zero surge/sway thrust, the boat drifts
                              # (hold heading alone); the heading loop then has the whole budget
uint8 position_mode           # added 2026-12-24 (F-01); 0 = HOLD keeps older senders unchanged

uint8 FILTER_SMOOTH = 0       # wave filter on: ride the jiggle, hold the mean (F-01)
uint8 FILTER_STIFF = 1        # filter bypassed: precise moves (last metre of docking)
uint8 wave_filter

float32 max_speed             # [m/s] limit for this segment, 0 = controller default
string source                 # which skill / feature sent it (one source at a time)
