# Dual-antenna heading from a GNSS receiver (UM982), one message per GNSS epoch.
#
# The receiver measures the direction of the baseline from its master antenna (ANT1, frame
# gnss_main) to its slave antenna (ANT2, frame gnss_aux). This message reports that baseline
# direction; turning it into the boat's yaw (the baseline's mounting angle in base_link) is
# gnss_frontend's job, using the URDF.
#
# Use the heading ONLY when valid is true (C-005): solution type NARROW_INT and the receiver's
# own baseline length within tolerance of the measured one.

std_msgs/Header header        # stamp: GNSS epoch of the solution; frame_id: gnss_main

float64 heading               # rad, [0, 2pi): true north, clockwise (compass), ANT1 -> ANT2
float64 yaw_enu               # rad, (-pi, pi]: same baseline as an ENU yaw (0 east, CCW) = pi/2 - heading
float64 pitch                 # rad: baseline elevation as the receiver reports it (sign: see docs/sensors/um982.md)
float32 heading_stddev        # rad, 1 sigma from the receiver (NaN if not reported)
float32 pitch_stddev          # rad

float32 baseline_length_m     # baseline length measured by the receiver in this solution
float32 baseline_expected_m   # tape-measured length from extrinsics.yaml (NaN if not configured)

# Receiver solution, Unicore enums (docs/sensors/um982.md, "Solution types")
uint8 SOL_COMPUTED = 0
uint8 SOL_INSUFFICIENT_OBS = 1
uint8 SOL_NO_CONVERGENCE = 2
uint8 SOL_COV_TRACE = 4
uint8 solution_status

uint8 TYPE_NONE = 0
uint8 TYPE_SINGLE = 16
uint8 TYPE_PSRDIFF = 17
uint8 TYPE_L1_FLOAT = 32
uint8 TYPE_NARROW_FLOAT = 34
uint8 TYPE_L1_INT = 48
uint8 TYPE_WIDE_INT = 49
uint8 TYPE_NARROW_INT = 50
uint8 solution_type

uint8 num_sats_tracked
uint8 num_sats_used

bool valid                    # true only at NARROW_INT with the baseline length check passed
string invalid_reason         # empty when valid; otherwise why (for logs and diagnostics)
