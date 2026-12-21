# Whole-boat health and the degraded mode the supervisor chose (T-204, D-015).
# /system/health/summary, reliable, transient local.

std_msgs/Header header
uint8 level                   # Health.OK / DEGRADED / FAILED / UNKNOWN: worst that matters
string mode                   # supervisor mode: NOMINAL | DEGRADED_<what> | HOLD | STOP
string reason
Health[] items                # latest report of every node that reports
