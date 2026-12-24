# DP controller -> actuator gate (T-203): what the thrusters should do, as the normalized
# ArduPilot Rover MANUAL-mode inputs of the OmniX frame (D-002). The gate is the only node
# that turns this into /mavros/rc/override; in profile sim the boat simulator reads it.
# 50 Hz while a motion feature is active; a gate treats > 0.2 s without a command as stale.
std_msgs/Header header
float32 surge                 # throttle   -1..1 (forward +)
float32 sway                  # lateral    -1..1 (left +, REP-103 body y)
float32 yaw                   # steering   -1..1 (counter-clockwise +, REP-103 body z)
geometry_msgs/Vector3 wrench  # what the controller asked for before normalization [N, N, N m]
bool saturated                # the demand did not fit; translation was scaled down (heading first)
bool shadow                   # computed but must NOT be sent to the thrusters
string source                 # node that computed it
