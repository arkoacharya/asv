# State of one feature (a capability made of one or more nodes), as the feature manager
# (asv_system, D-022) reports it on /system/features. Registry: asv_bringup/config/features.yaml.

string name                   # registry key, e.g. "hold_fast"
string id                     # plan ID, e.g. "F-01", "T-603"
string title

uint8 ACTIVATION_BOOT = 0     # brought up at start, never released (drivers, safety, localization)
uint8 ACTIVATION_ON_DEMAND = 1  # active only while a task holds a lease on it (or on a dependant)
uint8 activation

uint8 STATE_UNAVAILABLE = 0   # not allowed here: planned, disabled, or below the profile's status
uint8 STATE_STOPPED = 1       # managed nodes unconfigured, or unmanaged nodes not running
uint8 STATE_IDLE = 2          # configured (heavy setup done: engines loaded), inactive, ~0 CPU
uint8 STATE_STARTING = 3
uint8 STATE_ACTIVE = 4
uint8 STATE_STOPPING = 5
uint8 STATE_FAILED = 6        # a node refused a transition, crashed, or reports health FAILED
uint8 state

uint8 health                  # asv_interfaces/Health level of its nodes (worst of them)
string status                 # ladder: planned | skeleton | implemented | sim-verified | bench-verified | water-verified
string reason                 # one line: why unavailable / failed / what it is waiting for
string[] holders              # leases holding it directly ("pass_gates#3"), or "dependency of X"
string[] nodes                # fully qualified node names
uint32 restarts               # automatic restarts since boot
builtin_interfaces/Time since # when it entered `state`
