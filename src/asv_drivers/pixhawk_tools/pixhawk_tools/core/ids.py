"""MAVLink identities on the Pixhawk link, and the few MAVLink enums the tools read.

System IDs (design decision "System IDs" in docs/sensors/pixhawk.md):

    1    the Pixhawk (ArduPilot default MAV_SYSID / SYSID_THISMAV)
    245  the Jetson. ArduPilot's MAV_GCS_SYSID (SYSID_MYGCS before 4.7) is set to 245, so
         RC overrides are accepted from the Jetson only. A laptop ground station keeps its
         default 255: it can read and configure, but ArduPilot ignores its RC overrides,
         joystick and MANUAL_CONTROL (handbook 5.3: no control from shore in autonomy).

Component IDs inside the Jetson system: MAVROS 191 (MAV_COMP_ID_ONBOARD_COMPUTER), the
bench probe 194 (ONBOARD_COMPUTER2), the console's Vehicle panel 195 (ONBOARD_COMPUTER3), so
they can be on the link at once without sharing a (sysid, compid) pair, which would confuse
ArduPilot's routing table.

Values are plain ints so this module needs no pymavlink.
"""

VEHICLE_SYSID = 1
VEHICLE_COMPID = 1          # MAV_COMP_ID_AUTOPILOT1
JETSON_SYSID = 245
MAVROS_COMPID = 191         # MAV_COMP_ID_ONBOARD_COMPUTER
PROBE_COMPID = 194          # MAV_COMP_ID_ONBOARD_COMPUTER2
CONSOLE_COMPID = 195        # MAV_COMP_ID_ONBOARD_COMPUTER3: the console's Vehicle panel (T-414)
LAPTOP_GCS_SYSID = 255      # QGC / Mission Planner default; deliberately NOT the GCS id

# MAV_AUTOPILOT
MAV_AUTOPILOT_ARDUPILOTMEGA = 3
# MAV_TYPE values ArduPilot Rover reports
MAV_TYPE_GROUND_ROVER = 10
MAV_TYPE_SURFACE_BOAT = 11
MAV_TYPE_GCS = 6
MAV_TYPE_ONBOARD_CONTROLLER = 18
# HEARTBEAT.base_mode
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
# MAV_STATE (HEARTBEAT.system_status)
MAV_STATE = {0: 'UNINIT', 1: 'BOOT', 2: 'CALIBRATING', 3: 'STANDBY', 4: 'ACTIVE', 5: 'CRITICAL',
             6: 'EMERGENCY', 7: 'POWEROFF', 8: 'FLIGHT_TERMINATION'}

# ArduPilot Rover custom modes (Rover/mode.h, enum class Number)
ROVER_MODES = {0: 'MANUAL', 1: 'ACRO', 3: 'STEERING', 4: 'HOLD', 5: 'LOITER', 6: 'FOLLOW',
               7: 'SIMPLE', 8: 'DOCK', 9: 'CIRCLE', 10: 'AUTO', 11: 'RTL', 12: 'SMART_RTL',
               15: 'GUIDED', 16: 'INITIALISING'}

# Commands
MAV_CMD_SET_MESSAGE_INTERVAL = 511
MAV_CMD_REQUEST_MESSAGE = 512
MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246
MAV_RESULT = {0: 'ACCEPTED', 1: 'TEMPORARILY_REJECTED', 2: 'DENIED', 3: 'UNSUPPORTED', 4: 'FAILED',
              5: 'IN_PROGRESS', 6: 'CANCELLED'}

# RC_CHANNELS_OVERRIDE special values (MAVLink spec, ArduPilot GCS_Common.cpp)
OVR_IGNORE = 65535          # channels 1-18: leave this channel alone
OVR_RELEASE_LOW = 0         # channels 1-8: 0 releases the channel back to the receiver
OVR_RELEASE_HIGH = 65534    # channels 9-18: UINT16_MAX-1 releases (0 means ignore there)

# ArduPilot RCx_OPTION values the tools care about
RC_OPTION_NONE = 0
RC_OPTION_RC_OVERRIDE_ENABLE = 46
# RC_OPTIONS bits (RC_Channel.h)
RC_OPTIONS_IGNORE_RECEIVER = 1 << 0
RC_OPTIONS_IGNORE_OVERRIDES = 1 << 1
# SERVOn_FUNCTION 51..66 = RCIN1..RCIN16 passthrough
SERVO_FUNCTION_RCIN1 = 51


# AUTOPILOT_VERSION.board_version >> 16 = APJ_BOARD_ID (Tools/AP_Bootloader/board_types.txt).
# The CUAV Pixhawk V6X (first version) runs the generic "Pixhawk6X" firmware (FMUv6X, 53);
# the V6X-v2 has its own target. Flashing the wrong one is refused by the bootloader.
BOARDS = {0: 'SITL / unknown', 53: 'FMUv6X (firmware target Pixhawk6X: CUAV V6X v1, Holybro 6X)',
          57: 'ARK FMUv6X', 7001: 'CUAV-V6X-v2', 17001: 'CUAV-V6X-v2-ODID'}


def board_name(board_version: int) -> str:
    bid = (int(board_version) >> 16) & 0xFFFF
    return '%s (board id %d)' % (BOARDS.get(bid, 'unlisted board'), bid)


def rover_mode_name(custom_mode: int) -> str:
    return ROVER_MODES.get(int(custom_mode), 'MODE_%d' % int(custom_mode))


def decode_version(flight_sw_version: int):
    """AUTOPILOT_VERSION.flight_sw_version -> (major, minor, patch, type).

    ArduPilot packs it as major<<24 | minor<<16 | patch<<8 | FIRMWARE_VERSION_TYPE
    (type 255 = official release, 0 = dev, 64..192 alpha/beta/rc)."""
    v = int(flight_sw_version) & 0xFFFFFFFF
    return (v >> 24) & 0xFF, (v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF


def version_string(flight_sw_version: int) -> str:
    major, minor, patch, kind = decode_version(flight_sw_version)
    tag = {255: '', 0: '-dev'}.get(kind, '-beta' if 128 <= kind < 192 else '-rc' if kind >= 192 else '-alpha')
    return '%d.%d.%d%s' % (major, minor, patch, tag)
