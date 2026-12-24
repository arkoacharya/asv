# What guidance is doing (/guidance/status, 10 Hz while active).
std_msgs/Header header
string mode                   # IDLE | HOLD | FOLLOW
string goal_id
uint8 UNLOCKED = 0
uint8 LOCKED = 1              # heading frozen at lock_heading, lock profile in the controller
uint8 TURNING = 2             # unlocked ahead of a corner, heading slewing to the next leg
uint8 heading_lock
float32 lock_heading          # ENU yaw [rad] while LOCKED
string lock_reason            # why the lock engaged / released last ("straight leg 23 s", "corner in 2.5 s")
uint32 segment                # index of the path segment being followed
float32 progress              # along-path distance travelled [m]
float32 remaining             # along-path distance to the goal [m]
float32 cross_track           # signed cross-track error, left + [m]
float32 speed_ref             # along-track speed commanded [m/s]
float32 position_error        # HOLD: distance to the hold point [m]
# hold margin (T-412), HOLD with position only
float32 margin                # radius the boat should stay inside [m]
bool inside_margin
bool overpowered              # outside and not closing in: the push is stronger than the thrust
float32 max_excursion         # largest low-passed distance from the hold point since the hold began [m]
uint32 excursions             # times the boat left the margin since the hold began
float32 time_outside          # total time outside the margin since the hold began [s]
# what is held (added 2026-12-24 for the console, T-413)
geometry_msgs/Pose2D target   # HOLD: the hold point, odom frame (moves when the hold re-anchors);
                              # with hold_position false it follows the boat
bool hold_position
bool hold_heading
float32 heading_error         # reference minus measured heading [rad]
