# One thing that happened, for people and for the post-run report (/system/events,
# reliable, transient local, depth 200; always recorded). Decisions carry their reason.

std_msgs/Header header
string source                 # node name
string kind                   # dotted, stable: "feature.activated", "lease.expired", "skill.retry",
                              # "skill.tier_dropped", "mission.started", "safety.stop"
uint8 DEBUG = 0
uint8 INFO = 1
uint8 WARN = 2
uint8 ERROR = 3
uint8 severity
string task                   # mission task / skill / lease holder it belongs to, "" if none
string message                # one line: what and why
diagnostic_msgs/KeyValue[] data
