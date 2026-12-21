# One health report of one node (or one capability of it). Feature nodes publish it on
# /system/health on every change and at >= 1 Hz while active (asv_system FeatureNode).
# The feature manager folds it into FeatureState; the supervisor (T-204) into SystemHealth.

std_msgs/Header header
string node                   # fully qualified node name
string capability             # optional: which part ("detector", "gnss_heading"); "" = whole node

uint8 OK = 0
uint8 DEGRADED = 1            # works with reduced quality (input stale, fewer sensors, lower rate)
uint8 FAILED = 2              # cannot do its job
uint8 UNKNOWN = 3             # no report yet / not running
uint8 level

string message                # one line for people: what is wrong and what it does about it
diagnostic_msgs/KeyValue[] values   # numbers behind it ("rate_hz": "9.8")
