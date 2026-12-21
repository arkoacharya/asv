# Every feature in the registry (/system/features, reliable, transient local: late joiners
# get the latest). Published on every change and at 1 Hz.
std_msgs/Header header
string profile                # boat | bench | sim: which statuses may be activated
FeatureState[] features
