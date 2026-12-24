# /guidance/auto_hold/status (T-412): is auto-hold keeping the boat on station, and why (not).
std_msgs/Header header
bool enabled                  # switched by /guidance/auto_hold/enable (std_srvs/SetBool)
bool engaged                  # the boat may move (sim: always; boat: the actuator gate, T-203)
string state                  # off | not_engaged | yielded | blocked | waiting | holding
string reason                 # one line, for the console and logs
bool holding                  # state == holding: auto-hold owns the station_keep lease and its goal
string[] yielded_to           # the tasks (lease holders) moving the boat while it stands aside
