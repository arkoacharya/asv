# Health of one camera (driver process + its streams), published by camera_monitor at 1 Hz.
# Human-readable detail also goes to /diagnostics.

std_msgs/Header header
string camera                  # "oak" (later also the side cameras)

uint8 LEVEL_OK = 0
uint8 LEVEL_WARN = 1
uint8 LEVEL_ERROR = 2
uint8 level
string message

uint8 LINK_STARTING = 0        # waiting for the first frames after start or restart
uint8 LINK_STREAMING = 1       # every required stream is fresh
uint8 LINK_STALE = 2           # at least one required stream is silent
uint8 LINK_RESTARTING = 3      # the monitor asked the driver to restart
uint8 link
uint32 restarts                # requested by this monitor since it started
uint32 outages                 # times streaming stopped (restarts, USB drops, driver respawns)

# From the device's system logger (NaN when unknown, e.g. in simulation without it)
float32 chip_temperature_c
float32 css_cpu_percent
float32 mss_cpu_percent
float32 ddr_used_mb

float32 rgb_depth_offset_ms    # median |stamp difference| between paired colour and depth frames
StreamStatus[] streams
