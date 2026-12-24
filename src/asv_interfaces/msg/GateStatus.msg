# The actuator gate (T-203): may the Jetson drive, and what it is sending. 10 Hz and on every
# change, /control/gate/status. The one-bit version for other nodes is /control/autonomy_engaged.
std_msgs/Header header

uint8 IDLE = 0                # sends nothing: the pilot has the boat, or nobody (latched: `reason`)
uint8 ENGAGING = 1            # sends neutral, waiting for the Pixhawk to accept the Jetson
uint8 ENGAGED = 2             # controller commands reach the thrusters; neutral when there are none
uint8 state
string reason                 # why it is in this state / what it is waiting for, for people

# What the Pixhawk's control switch script reports (NAMED_VALUE_FLOAT "SWITCH")
int8 SWITCH_UNKNOWN = -1      # script not heard: the gate refuses to engage
int8 SWITCH_LOCKED = 0
int8 SWITCH_PILOT_WAITING = 1 # pilot side, waiting for a centred throttle stick
int8 SWITCH_PILOT = 2
int8 SWITCH_JETSON_SILENT = 3
int8 SWITCH_JETSON_DRIVING = 4
int8 SWITCH_REFUSED = 5       # Jetson side, but a Pixhawk parameter is wrong (see its message)
int8 switch_state
bool practice                 # script in practice mode: transmitter off -> the Jetson may drive

bool armed
string mode                   # ArduPilot mode

# What goes out (our axes: forward +, left +, counter-clockwise +) and as RC values
float32 surge
float32 sway
float32 yaw
uint16 pwm_steering
uint16 pwm_throttle
uint16 pwm_lateral
bool neutral                  # zero is being sent although engaged; `reason` says why
bool shadow                   # gate parameter: engages but always sends neutral
string source                 # whose command is being passed on
