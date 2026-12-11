# Pixhawk V6X link (MAVLink over Ethernet, MAVROS)

T-105. The Jetson talks to the CUAV Pixhawk V6X (ArduPilot Rover) over **Ethernet, UDP,
MAVLink2**, through **MAVROS** with a plugin allowlist. A ROS-free probe tests the link on
the bench, a monitor owns the message rates and publishes `/pixhawk/status`, and a simulator
speaks ArduPilot's MAVLink for tests. Nothing here arms the vehicle or moves a thruster: the
only RC override the tools send goes to an unused channel.

Status: **sim-verified** (simulator and ArduPilot Rover 4.7.2 SITL, 2026-11-30); bench next.

## What is where

| Piece | Where | Job |
| --- | --- | --- |
| Link parameters | `src/asv_bringup/config/boat/ardupilot_link.yaml` | Addresses, ports, system IDs, override timeout, hazard checks: one source of truth for the probe, the launch file and the host script |
| `pixhawk_probe` | `pixhawk_tools` (pymavlink, no ROS) | Bench test; `--apply-link-params` writes the link baseline |
| `pixhawk_monitor` | `pixhawk_tools` (rclpy) | `/pixhawk/status`, `/diagnostics`; re-requests any message below plan |
| `pixhawk_sim` | `pixhawk_tools` | ArduPilot-like link: ports, parameters, overrides, reboots, faults |
| MAVROS config | `src/asv_bringup/config/boat/mavros.yaml` | IDs, plugin allowlist, timesync |
| Launch | `src/asv_bringup/launch/mavros.launch.py` | `link:=eth|usb|serial`, `sim:=true`, `gcs_url:=` |
| Host setup | `scripts/setup_pixhawk_host.sh` | pymavlink, geoid, udev (USB), NetworkManager profile, `--check` |

## Network and identities

| Item | Value | Where set |
| --- | --- | --- |
| Pixhawk address | 192.168.144.14/24 (ArduPilot default) | `NET_IPADDR0-3`, `NET_NETMASK` |
| Jetson address (wired port) | 192.168.144.10/24, no gateway, never the default route | `setup_pixhawk_host.sh` (profile `asv-boat-eth`) |
| MAVROS port | Pixhawk `NET_P1` = **UDP client** -> 192.168.144.10:14550 | `NET_P1_*` |
| Tools port | Pixhawk `NET_P2` = **UDP server** on :14560 (probe, bench GCS) | `NET_P2_*` |
| Pixhawk system | 1 (`MAV_SYSID`; `SYSID_THISMAV` before 4.7) | default |
| Jetson system | **245**, MAVROS component 191, probe component 194 | `mavros.yaml`, probe |
| Accepted GCS (RC overrides) | **245 only** (`MAV_GCS_SYSID`; `SYSID_MYGCS` before 4.7) | baseline |
| Override timeout | 0.5 s (`RC_OVERRIDE_TIME`; default 3 s) | baseline (T-201 owns tuning) |

Message plan (the Jetson asks for these with `SET_MESSAGE_INTERVAL`; `core/streams.py`):

| Message | Hz | Why | MAVROS topic |
| --- | --- | --- | --- |
| RC_CHANNELS | 20 | pilot sticks, mode and override switches: RC takeover detection | `/mavros/rc/in` |
| SERVO_OUTPUT_RAW | 20 | what the thrusters got (shadow mode, system ID, gate check) | `/mavros/rc/out` |
| ATTITUDE | 10 | Pixhawk EKF cross-check | `/mavros/imu/data` |
| GPS_RAW_INT, GLOBAL_POSITION_INT | 5 | Pixhawk GNSS / EKF cross-check (optional) | `/mavros/global_position/*` |
| SYS_STATUS | 2 | sensor health, battery | `/mavros/sys_status` |
| EKF_STATUS_REPORT | 2 | Pixhawk EKF health (optional; MAVROS has no topic: probe only) | — |
| SYSTEM_TIME | 1 | FCU boot time (reboots) | — |
| BATTERY_STATUS | 1 | power module (optional) | `/mavros/battery` |

About 6 kB/s with the 50 Hz overrides: nothing for Ethernet, 6 % of a 921600 serial fallback.

## Wiring

- **Pixhawk ETH port -> Jetson RJ45.** The V6X's Ethernet port is a small JST-GH connector
  (Pixhawk connector standard; check the pin order in CUAV's V6X manual before making a
  cable); CUAV sells an adapter board to RJ45. A normal RJ45 patch cable from the adapter to
  the Jetson: both ends auto-negotiate (the Pixhawk's PHY is 100BASE-TX). Keep it short and
  away from thruster power cables; strain-relieve the JST end.
- **Home-made cable** (4-pin JST-GH -> RJ45 plug into the Jetson). Pin order is the
  Pixhawk FMUv6X convention and NOT yet checked against CUAV's own V6X pinout: check it, and
  record it here as MEASURED once the link comes up. The Jetson is the computer side, so the
  Pixhawk's TX pair lands on the Jetson's receive pins (3/6). Both PHYs auto-MDIX, so a pair
  swap only costs auto-negotiation time; a split pair (TX+ and TX- not twisted together) is
  what breaks a 100BASE-TX link.

  | Pixhawk ETH pin | Signal | RJ45 pin | T568B colour | Pair |
  | --- | --- | --- | --- | --- |
  | 1 | TX+ | 3 | white/green | A (twisted) |
  | 2 | TX- | 6 | green | A |
  | 3 | RX+ | 1 | white/orange | B (twisted) |
  | 4 | RX- | 2 | orange | B |
  | — | — | 4, 5, 7, 8 | blue, brown pairs | unused |

  Easiest: cut a Cat5e/Cat6 patch cable (keep the factory RJ45 end), untwist at most 1-2 cm at
  the JST end, keep it under ~1 m. Check: continuity pin to pin, no shorts between any two
  wires, then `ethtool <iface>` "Link detected: yes", 100Mb/s Full.
- Later the **Livox Mid-360 also needs Ethernet** and the Orin Nano dev kit has one RJ45:
  a small switch on the boat, or a USB 3 Ethernet adapter for one of them (Q-021). The
  addressing above already leaves room (one boat subnet, no gateway).
- **USB** (Pixhawk USB-C -> Jetson): first setup and the bench only. On the boat USB stays
  unplugged (a USB data link resets with the Jetson, and USB power would back-feed).
- **Serial fallback**: TELEM2 (SERIAL2) to a Jetson header UART (`/dev/ttyTHS1`) at 921600;
  `link:=serial` and `pixhawk_probe --link serial --apply-link-params` set it up.

## Bring-up

Each step has an exit check. Steps 1-5 need only the Pixhawk on the bench (USB power is
fine), no battery, no thrusters.

### 0. Software on the Jetson

```bash
cd ~/asv && git pull && rosdep install --from-paths src --ignore-src -y   # brings MAVROS
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release && source install/setup.bash
sudo ./scripts/setup_pixhawk_host.sh            # dry run: read what it would do
sudo ./scripts/setup_pixhawk_host.sh --install  # pymavlink, geoid (internet), udev, network profile
ros2 launch asv_bringup mavros.launch.py sim:=true     # in a second terminal: ros2 topic echo /pixhawk/status --once
```

Exit: `/pixhawk/status` shows `link: 2` (STREAMING), `level: 0` within ~15 s. If MAVROS
dies with "GeographicLib exception: File not readable ... egm96-5.pgm", step 3 of the
host script did not run (it needs internet once).

### 1. Firmware

Flash **ArduRover 4.7.x stable** with QGroundControl or Mission Planner over USB. Target:
**Pixhawk6X** for the CUAV V6X (first version), **CUAV-V6X-v2** for the v2 (the bootloader
refuses the wrong one). Exit: `ros2 run pixhawk_tools pixhawk_probe --transport usb --no-override`
prints `firmware ArduPilot 4.7.x` and the board id (53 = FMUv6X, 7001 = V6X-v2).

### 2. Link parameters (over USB)

```bash
ros2 run pixhawk_tools pixhawk_probe --transport usb --apply-link-params --reboot
```

The probe writes only what differs, refuses when armed, and reboots as often as ArduPilot
needs (`NET_ENABLE` makes `NET_Pn_TYPE` appear after a reboot, which makes the port's own
parameters appear after another one; SITL shows them at once). Exit: every `param` line PASS.

### 3. Cable and network

Plug the Ethernet cable, then `./scripts/setup_pixhawk_host.sh --check`. Exit: carrier 1 and
100 Mb/s, the Jetson has 192.168.144.10/24, no default route on that port, MAVLink packets
arrive on :14550 (ping 192.168.144.14 should answer too; if only ping fails, trust the
MAVLink line).

### 4. Probe over Ethernet

```bash
ros2 run pixhawk_tools pixhawk_probe          # tools port; works while MAVROS runs too
```

Exit (expected on a wired link): rates PASS, **0 lost packets**, TIMESYNC p95 < 20 ms
(expect a few ms), **override handshake PASS** (an unused channel 9-16 follows the test
values: proves ArduPilot accepts system 245). With the RC receiver bound and on, the probe
also measures the override timeout: expect 0.5-0.6 s.

### 5. MAVROS + monitor

```bash
ros2 launch asv_bringup mavros.launch.py
ros2 topic echo /pixhawk/status --once
ros2 topic hz /mavros/rc/in                    # 20 Hz
```

Exit: STREAMING / level 0 within ~10 s of start; `interval_requests` = 7 the first time
(one per measured message), unchanged afterwards; `round_trip_ms` a few ms.

### 6. Faults (bench)

| Do | Expect |
| --- | --- |
| Unplug the Ethernet 5 s, replug | `/pixhawk/status` DISCONNECTED (level 2) within 3 s; STREAMING again within ~5 s of replug |
| Reboot the Pixhawk (power, or `--reboot` from the probe) | reconnect; `interval_requests` grows by ~7 (rates are volatile on ArduPilot 4.7); STREAMING again |
| `pkill -f mavros_node` | respawned after 2 s; STREAMING again |
| Run the probe while MAVROS runs | both work (different ports, different component IDs) |

### 7. Bench bag

```bash
ros2 bag record -s mcap --storage-preset-profile zstd_fast /pixhawk/status /mavros/state \
  /mavros/rc/in /mavros/rc/out /mavros/imu/data /mavros/sys_status /mavros/timesync_status \
  /diagnostics -o ~/bags/pixhawk_bench_$(date +%F)
```

2 minutes, sticks moved, override switch toggled (once T-201 assigns it).

### 8. On the boat (Phase 2: T-201, T-203, T-207, T-208)

RC override switch (`RCx_OPTION 46`) assigned and set in `pixhawk.yaml`
(`override_switch_channel`), failsafes, Motor Test, then the actuator gate. Not part of T-105.

## Topics

| Topic | Type | Rate | From |
| --- | --- | --- | --- |
| `/pixhawk/status` | `asv_interfaces/AutopilotStatus` | 1 Hz | pixhawk_monitor |
| `/mavros/state` | `mavros_msgs/State` | 1 Hz (heartbeat) | MAVROS |
| `/mavros/rc/in`, `/mavros/rc/out` | `mavros_msgs/RCIn`, `RCOut` | 20 Hz | MAVROS |
| `/mavros/rc/override` | `mavros_msgs/OverrideRCIn` | 50 Hz | **actuator gate only** (T-203) |
| `/mavros/imu/data` | `sensor_msgs/Imu` (`frame_id pixhawk_link`) | 10 Hz | MAVROS |
| `/mavros/global_position/raw/fix`, `/global` | `sensor_msgs/NavSatFix` | 5 Hz | MAVROS |
| `/mavros/sys_status`, `/mavros/battery` | `mavros_msgs/SysStatus`, `sensor_msgs/BatteryState` | 2 / 1 Hz | MAVROS |
| `/mavros/timesync_status` | `mavros_msgs/TimesyncStatus` (best effort) | 10 Hz | MAVROS |
| `/diagnostics` | `pixhawk_monitor: link`, `pixhawk_monitor: streams`, `mavros: ...`, `mavros_router: ...` | 1 Hz | both |

MAVROS publishes no TF (`tf.send: false`): our EKFs own `map` and `odom` (D-007).

## Troubleshooting

| Symptom | Cause | Fix |
| --- | --- | --- |
| Probe: no heartbeat over Ethernet | Pixhawk not configured, wrong address, cable | Step 2 over USB; `--check`; `ping 192.168.144.14` |
| `--check`: carrier 0 | cable / adapter / JST seated | reseat; another cable; link LED on the RJ45 |
| `--check`: no MAVLink on :14550 but ping works | `NET_P1_IP` not the Jetson, `NET_P1_PROTOCOL` not 2, no reboot after the change | probe over the tools port or USB shows the `param` lines |
| `--check`: cannot listen on :14550 | MAVROS is running (it owns the port) | use the probe (tools port) instead |
| MAVROS aborts: GeographicLib exception egm96-5 | geoid dataset missing | `sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh` (internet) |
| Override handshake FAIL, `MAV_GCS_SYSID = 255` | Jetson not accepted as GCS | step 2 (`--apply-link-params`) |
| Override handshake FAIL, switch LOW | the pilot disabled Jetson control | switch HIGH (LOW also clears every override at once) |
| Override handshake FAIL, `RC_OVERRIDE_TIME = 0` | 0 disables overrides (it does not mean "no timeout") | 0.5 (baseline) |
| Rates at a quarter of plan for ~30 s after start | a parameter download on that port (ArduPilot slows every stream 4x meanwhile) | do not run MAVROS's param plugin (allowlist); download on the tools port |
| Monitor WARN "no RC receiver" | RC_CHANNELS chancount 0 | bind / power the receiver; never run thrusters without it (below) |
| Monitor WARN round trip > 20 ms on Ethernet | Jetson overloaded, or a switch/cable problem | `top`; another cable; SITL reads 10-25 ms (simulation timing), a board a few ms |
| Rates drop after a Pixhawk reboot | ArduPilot 4.7 forgets requested intervals at reboot | the monitor re-requests within ~5 s (`interval_requests` grows) |
| `ros2 topic echo /mavros/timesync_status` prints nothing | best-effort publisher | `--qos-reliability best_effort` |
| Two FCUs / garbled state with SITL and the simulator running | both send to :14550 | run one |

## Pitfalls found while building this

1. **A parameter download slows every stream on that port 4x** (ArduPilot `GCS_Common.cpp`,
   `if (_queued_parameter) interval_ms *= 4`; same for mission and FTP transfers). MAVROS's
   param plugin downloads all ~1300 parameters at every connect: measured on Rover 4.7.2
   SITL, 36 s of RC_CHANNELS at 5 Hz instead of 20 after each MAVROS start. So the param,
   waypoint and ftp plugins stay off; parameters go over the tools port. (E-020)
2. **No receiver ever seen = the last override value stays** after the timeout
   (`RC_Channel::update`: nothing else writes `radio_in`). The timeout only "returns control
   to the transmitter" if there is one. The boat never runs thrusters without a bound
   receiver and the throttle failsafe (`FS_THR_ENABLE`), checked by the probe; T-201/T-207
   prove it on the water.
3. **`RC_OVERRIDE_TIME 0` disables overrides, `-1` never times out.** Both are refused by
   the hazard check.
4. **ArduPilot accepts RC overrides only from `MAV_GCS_SYSID`** and drops the rest silently;
   MAVROS's default system id is 1. The probe's handshake proves acceptance without moving
   anything.
5. **The override switch LOW clears all overrides instantly** and MIDDLE changes nothing:
   use a 2-position switch for it (T-201).
6. **A MAVROS UDP endpoint without a fixed peer follows the last sender.** A stray MAVLink
   packet to the Jetson's :14550 (Wi-Fi, a laptop tool) would redirect our overrides. MAVROS
   binds to the boat address only; nothing on Wi-Fi should send to the Jetson's 14550.
7. **ArduPilot 4.7 renamed** `SYSID_THISMAV`/`SYSID_MYGCS`/`SRn_` to `MAV_SYSID`/
   `MAV_GCS_SYSID`/`MAV(n+1)_`; the tools pick the name from the firmware version.
8. **MAVROS aborts without the geoid dataset** (not a warning: the process exits).
9. **MAVROS's command plugin matches acks by command id**: concurrent `set_message_interval`
   calls get each other's acks ("ACK for command 511 already processed"); the monitor sends
   one at a time.
10. **rclpy refuses a severity change at one logging call site** (crashed the first monitor
    on its first level change, E-021).
11. Naming the MAVROS node in a launch file renames *every* node in its process (`__node`
    remap): the launch leaves it unnamed; the console sees the link through `/pixhawk_monitor`.

## Design decisions

### Transport: Ethernet (UDP), serial fallback, USB for setup only (D-020)

| Option | For | Against |
| --- | --- | --- |
| **Ethernet, UDP** (chosen) | 100 Mbit/s; transformer-isolated; locking connector; no USB enumeration or reset when the Jetson reboots; several logical ports (MAVROS + tools at once); same network as the Mid-360; architecture choice | needs ArduPilot >= 4.5, an adapter cable, a switch once the Mid-360 arrives |
| TELEM2 UART at 921600 | simplest electrically; no network setup | 115 kB/s; one client per port; a header UART to wire (kept as the tested fallback) |
| USB | no extra cable | Jetson reboot = USB reset; back-feeds 5 V; connector not made for vibration (setup and bench only) |

UDP, not TCP: a stale override is worse than a lost one, and TCP would retransmit and block
behind a lost segment. Pixhawk as **UDP client** for MAVROS: it sends from boot without
waiting to be contacted, and MAVROS restarts pick the stream up immediately. A second port
as **UDP server** for tools, so the probe and a bench GCS work while MAVROS runs.

### Bridge: MAVROS with an allowlist

| Option | For | Against |
| --- | --- | --- |
| **MAVROS** (chosen, D-002) | apt package; RC override, timesync, commands; diagnostics with packet counts | loads ~25 plugins by default, some of which can command the vehicle, one of which slows the streams (pitfall 1) |
| ArduPilot DDS (AP_DDS, micro-ROS) | native ROS 2 topics | needs the micro-ROS agent; its control topics bypass our gate design; no MAVLink tools port at the same time unless both run; younger |
| Own pymavlink node | full control of timing | re-implements timesync, commands, diagnostics; Python at 50 Hz on the control path |

Allowlist (denylist `*`, allowlist re-admits): `sys_status, sys_time, command, rc_io, imu,
global_position, home_position`. Not loaded: every plugin that could move the boat outside
the actuator gate (`setpoint_*`, `manual_control`, `actuator_control`, `waypoint`,
`geofence`, `rallypoint`) and `param`, `ftp` (pitfall 1). Verified: MAVROS logs "Plugin X
ignored" for each and the ROS graph has no `/mavros/setpoint_*` topics.

### System IDs: the Jetson is the only GCS

MAVROS and the probe send as system **245**, set as `MAV_GCS_SYSID`. Alternative: the
common recipe, MAVROS as 255 (QGC's id). Then a laptop QGC shares the id: its joystick or
RC overrides would be accepted, and its heartbeat would keep ArduPilot's GCS-failsafe timer
alive while the Jetson is dead. With 245, a laptop GCS (255) can still read, configure and
change modes on the bench, but cannot drive (handbook 5.3: no control from shore in
autonomy). Probe and MAVROS use different component IDs (194, 191) so ArduPilot's routing
table never sees two senders with one (sysid, compid).

### Message rates: owned by the Jetson

| Option | For | Against |
| --- | --- | --- |
| **`SET_MESSAGE_INTERVAL` from the monitor, re-requested when low** (chosen) | exact per message; survives FCU reboots (4.7 forgets requests at reboot) and anyone else changing them; no parameter to drift | a few requests after each connect |
| `MAVn_` stream-rate parameters | set once | groups, not messages; the MAVn index of a network port depends on how many serial ports also run MAVLink; another tool's request overrides them |
| MAVROS `set_stream_rate` (REQUEST_DATA_STREAM) | one call | groups; deprecated in ArduPilot |

The monitor requests only messages whose measured rate is below 60 % of plan, at most every
5 s per message with backoff; one request at a time (pitfall 9).

### Monitor off the control path

`pixhawk_monitor` reports and keeps rates flowing; it never gates anything. The actuator
gate (T-203) reads `/mavros/state` and `/mavros/rc/in` itself, so a monitor crash cannot
stop or start the thrusters.

### Simulator vs SITL

The simulator models the link, not the vehicle, and every behaviour the tests rely on was
first seen in ArduPilot Rover 4.7.2 SITL with the same probe (`test/sitl_compare.py`):

| Scenario | SITL | Simulator |
| --- | --- | --- |
| Factory -> `--apply-link-params --reboot` | PASS (1 reboot: SITL shows NET_Pn_ trees at once) | PASS (3 reboots, as the docs say a board needs) |
| Linked: rates, loss, handshake, timeout | PASS, timeout measured 0.54-0.56 s | PASS, 0.55 s |
| `MAV_GCS_SYSID 255` | refused, diagnosed | refused, diagnosed |
| `RC_OVERRIDE_TIME 0` | refused + hazard FAIL | same |
| `RC_OPTIONS` bit 1 | refused + hazard FAIL | same |
| Switch on the test channel | test moves to the next channel, PASS | same |
| `PARAM_ERROR` for unknown names (4.7) | yes | yes (4.6: silence, modelled) |
| MAVROS + monitor | STREAMING within ~12 s, all 7 measured messages at plan | same |
| Param download slowdown | 4x slower streams for 36 s | not modelled (plugin off) |

SITL has no `NET_IPADDR`/`NET_NETMASK`/`NET_DHCP` (host sockets); the probe marks them INFO
with `--sitl` or board id 0.

## Measured on our unit

To fill in from the bench (MEASURED): firmware, board id, link speed, TIMESYNC round trip
p50/p95, loss over 10 minutes, measured override timeout, time to STREAMING after MAVROS
start and after a Pixhawk reboot.
