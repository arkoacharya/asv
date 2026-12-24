# asv_console

The operator console: one page in any browser on the boat's network to watch, tune and run
the boat. Camera with detections and the heading tape, chart, navigation, missions with a
preflight, every parameter of every node, processes, recordings and logs, and the one place the
thruster and transmitter mapping is set (Vehicle view).

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (tests; ROS node against the sensor simulators; Hold view against the sim stack, sim_e2e.py section 8; Vehicle view through the ROS node against pixhawk_sim, its link and model against ArduPilot SITL) | 1+ (grows every phase) | T-112, T-413, T-414 | Python + HTML/JS | its own process on the Jetson |

## Use

```bash
# On the boat (with or without the rest of the stack running):
ros2 launch asv_bringup console.launch.py                  # http://<jetson-ip>:8090
#   the camera view works in either camera mode: raw images, or the camera's H.265 decoded by
#   the console itself (no decoder node needed; decoder:=true only adds one for other tools)
ros2 launch asv_bringup console.launch.py competition:=true

# Anywhere, no ROS and no hardware (a simulated boat, same page, same rules):
ros2 run asv_console console_sim                           # or: cd src/asv_console && python3 -m asv_console.sim_main
python3 -m asv_console.sim_main --fault gnss_heading       # practise with a fault
```

Open the page, enter your name once, press **Take control** to change anything. Watching is
free for any number of browsers (laptop, phone, a judge's tablet). Keys 1-9, 0 and - switch views.
**Day / Dusk / Night** (top right) follow a ship's chart display: Day for a sunlit tent, Night
keeps your eyes dark-adapted.

| View | What it is for |
| --- | --- |
| 1 Conn | The run screen: camera with detections drawn on their own frame, heading tape spanning the camera's 80 deg field of view (a buoy's tick sits above the buoy), chart, compass / attitude / speed / position, mission timeline with time budget, what is seen now |
| 2 Camera | Annotated / colour / colour + depth / depth; depth under the cursor (click pins); snapshot for the dataset; **record video** for a chosen length; display brightness for glare; every camera control the driver exposes, with named profiles per light; camera restart for `i_` parameters |
| 3 Chart | Course in metres from the datum: geofence, task hints, planned path, tracks with sigma, trail, detections as bearing rays; measure (shift-drag) |
| 4 Nav | UM982 position and heading (C-005 validity and why not), VN-200 attitude; plots: heading UM982 vs VN-200 vs magnetic and their differences (T-111, D-004), roll/pitch, speed, yaw rate, satellites, sigma, clock offset (D-019) |
| 5 Missions | Mission files, their tasks and tiers, parameters for this run, preflight (status tiles + manual checklist), arm / start / release / abort, the current run |
| 6 Hold | **Hold here** (position, heading or both; margin; heading lock; wave filter; time limit), **Release**, auto-hold on/off; a top-down plot of the hold point, the margin circle, the boat and its trail; distance, heading error, excursions; what the controller does (estimated push, thrust used, the three inputs, SHADOW or live); hold events; *Can a hold move the boat?* (odometry, features, where the commands go, mode); on the simulator a **push pad** (T-413, below) |
| 7 Tune | Curated panels (controller gains with gain sets, detector, tracker) and every parameter of every node from its own descriptor: set live, revert to first-seen values, export YAML |
| 8 System | Console mode (practice / competition), processes (start what is missing; safety layers cannot be stopped from here), diagnostics, Jetson load and heat, the console's inputs and their rates, simulator faults |
| 9 Logs | /rosout of every node, the audit log (every operation, allowed or refused), operator notes |
| - Vehicle | **The only place the thruster and RC mapping is set** (T-414, below): the OmniX top view with each thruster's motor number (fixed by its corner), output pin, direction, label and spin-check; **Spin** one thruster at low throttle and say which one moved, the panel works out the corrected wiring; the transmitter's functions (turn, forward, sideways, mode, takeover, arm) with live values and **Detect**; **Read** / **Apply** (write, reboot, read back); save, load, reset; the Pixhawk's parameters next to the editor's |
| 0 Record | rosbag2 sessions with presets (missions record themselves while RUNNING); **camera video** for a chosen length (10 s to 30 min, or minutes and seconds), with the videos on the boat to play, download or delete. While a video records: a red **● REC 0:42 / 1:00** badge in the header on every view (click: Record view), a red frame and the same badge on the camera picture, and ● REC in the browser tab title |

The status rail across the top has one tile per subsystem: e-stop, autopilot, thrusters,
GNSS, heading, IMU, camera, clock, localization, mission, recording, battery, Jetson. The
colour bar and the value carry the verdict, the tooltip says why. A subsystem that has never
spoken shows *not running* with the task that builds it; one that went silent shows *stale*
with its age. A missing input is never green.

## Safety rules (enforced on the boat, `core/authority.py`)

1. **One operator.** Changing anything needs the control lease: one browser holds it, renews it
   every 3 s, loses it 10 s after the page closes. Taking over is deliberate and logged.
2. **Run lock** (handbook 5.3: no control information to or from the boat in autonomous mode).
   In *competition mode*, while a mission runs or the actuator gate is active, the boat refuses
   every operation from the console, the abort included: stopping the boat is the RC takeover
   switch and the wireless e-stop, which never depend on Wi-Fi. Competition mode cannot be
   switched off during a run, and a failed preflight cannot be overridden in it. In *practice
   mode* abort and live tuning stay available, all logged.
3. **The console never steers.** It has no thruster, setpoint or joystick operation; only the
   actuator gate writes `/mavros/rc/override` (conventions section 8). Manual driving is the RC
   transmitter (handbook: driving through a laptop is strongly discouraged). What it may do
   (C-022, Apon 2026-12-24) is ask the boat to **hold where it is**, the way a mission task
   does: a station_keep lease as holder `console` and one `/guidance/hold` goal at the boat's
   own position. Guidance and the controller do the holding; nothing the operator types
   becomes a thrust. A console hold is refused in competition mode (the mission decides),
   while a mission runs and while another task moves the boat; it ends at its time limit
   (`hold_max_s`, 15 min) even with the laptop gone. Link loss does not stop it: the stops are
   Release, the RC takeover and the e-stop. The one other exception (C-023, Apon 2026-12-25)
   is the Vehicle view's **spin test**: ArduPilot's own Motor Test, one thruster, at most
   `spin_max_pct` (20 %) for at most `spin_max_s` (5 s) timed by the Pixhawk itself, only in
   practice mode with the boat disarmed and nothing else moving it, after the operator ticks
   *thrusters clear*. It exists to check the wiring, never to drive.
4. **Safety layers are protected.** Processes marked `protected` (gate, supervisor) start from
   here but never stop from here; parameters of nodes in `protected_param_nodes` are read-only.
5. **One owner per device.** A start is refused while the device's driver node (the `devices`
   map in `processes.yaml`, e.g. `vn200: /vn200/vn200`) or one of the process's own nodes is
   already in the ROS graph, whoever started it: a second driver on one serial port corrupts
   both streams. The console still stops only what it started itself.
6. **Everything is written down.** `audit.jsonl` holds every operation and its outcome; each
   recording gets a `console.json` with who started it, the mission, every parameter change
   and note during it; each run gets `runs/<run_id>.json` with the goal and the preflight.

## Hold from the console and the hand-push test (T-413)

**Hold here** holds the boat where it is (position, heading or both, PLAN.md feature 4) with
the margin chosen; **Release** ends it; pressing Hold again while holding **re-anchors** at the
boat's position now. Auto-hold (T-412) steps aside while the console holds and takes over again
after a Release if it is on. When missions are written, each says which of these it uses; the
buttons stay for testing.

On the simulator (`ros2 launch asv_bringup sim.launch.py`, or the laptop simulator below) the
**push pad** pushes the boat: eight map directions and two twists, 40 / 80 / 160 N for
2 / 6 / 15 s. Watch the distance leave the margin circle (amber, `hold.left_margin`), the
controller's estimated push rise, and the boat come back (`hold.recovered`). A long push above
what the thrusters answer (about 130-145 N straight, 85 N on a diagonal, GUESS until T-401)
is `hold.overpowered`; farther than 10 m, the hold re-anchors where the push left it
(`hold.reanchored`, asv_guidance README).

On the real boat the same buttons hold the real boat only when these are true; *Can a hold
move the boat?* in the view says which is missing:

| Needs | Today (2026-12-24) | Exit check |
| --- | --- | --- |
| RC receiver and the strict channel 6 switch (`control_switch.lua`) | receiver works; strict switch installed (practice mode), bench tests next | thrusters off, `/mavros/rc/out` outputs 3-6: ch6 HIGH -> 1500 whatever the sticks do; transmitter off -> `practice_mode.py status` says PILOT side |
| Thruster outputs mapped to corners on the hull (PLAN.md feature 3) | Vehicle view built (T-414); saved params, unverified on the hull | Vehicle view: all four thrusters spin-checked ✓ |
| Actuator gate (T-203) | not started | `/control/autonomy_engaged` true only with the takeover released |
| Odometry from the VN-200 and UM982 (PLAN.md feature 1) | not built | `/odometry/local` at 50 Hz, Odometry row green |
| Feature statuses allowed by the profile | hold_fast and guidance are sim-verified: refused by profile boat | start with `boat.launch.py profile:=bench` for the shadow test |

The test, in that order: (1) **shadow**, thrusters unpowered: profile bench, Hold here, push
the hull by hand, see the distance and the controller's push and inputs answer (the view says
SHADOW: nothing is sent); (2) **live** in the water once the gate exists: Hold here with the
RC transmitter in hand, push on the hull away from the thrusters, Release or take over.
Keep hands and lines clear of the T200 propellers.

## Vehicle setup: thrusters and transmitter (T-414)

Apon, 2026-12-25: the numbering and channel mixing were mixed up before and the boat navigated
wrongly, so this view is **the only place the mapping is set**. Everything else reads it: the
active mapping is `~/asv_data/vehicle/active.yaml`, written only after a successful Apply; the
repo's `asv_bringup/config/boat/vehicle.yaml` is the design default (*Reset*). `pixhawk_monitor`
takes the takeover channel from it, `pixhawk_probe` reports whether the Pixhawk still matches
it, `mavros.launch.py sim:=true` gives it to the simulated Pixhawk, and the actuator gate
(T-203) takes its channels, stick reversal and calibration from it (re-read while the gate is
idle). `PILOT_STEER_TYPE` is written only here; the probe and `control_switch` check it. Spins
and Apply are refused while the gate is engaging or engaged (channel 6 low first).

**On the boat, the first time** (MAVROS running, so the panel reaches the Pixhawk through
MAVROS's tools endpoint; the probe must not run at the same time):

1. Take control, open **Vehicle** (key `-`). *Pixhawk via MAVROS tools port* goes green.
2. **Read Pixhawk**. The editor holds the design default; *Pixhawk differs* lists what Apply
   would change (*Parameters: Pixhawk vs editor* at the bottom). If the Pixhawk's own mapping
   is the one you believe in, **Take the Pixhawk's**.
3. **Apply to Pixhawk…**: tick *thruster power is OFF*, Apply. It writes the differences, reboots
   the Pixhawk (about 10 s; MAVROS reconnects) and reads everything back. It also sets
   `PILOT_STEER_TYPE 3` (E-036: with the default 0, Rover reverses the turn whenever the
   throttle is negative, so a Jetson command "astern while turning right" turns left).
4. Power the thrusters, boat on its stand or tied in the water, nothing near the propellers.
   Tick **Thrusters clear**. Press **Spin** on each row (10 %, 2 s). After each: click the
   thruster that moved, then which way the water (or air) went. A correct one gets ✓.
5. If any was wrong, **Put the fix in the editor** (after all four), Apply again (power off),
   spin all four again. Done when all four show ✓.
6. **Transmitter**: wiggle each stick; its row's bar and its channel below move. Pushing right
   or up must show **+**; if a stick reads backwards, set it *Reversed* (the gate reverses its
   commands the same way). Or press **Detect** and do what it says. Switches show their meaning
   (takeover: PILOT side / JETSON side); a switch that reads backwards is reversed **on the
   FS-i6** (`control_switch.lua` reads switches as raw PWM). Apply after any change.
7. Optional whole-boat check: armed in MANUAL with the sticks, *Checks* says whether every
   thruster output follows the sticks as the mapping says.

The STOP button sends ArduPilot's stop (the test also stops by itself at its time). The arm
switch does **not** stop a motor test (SITL, pitfall 38): thruster power and the e-stop do.

## Extending it (no code changes)

| To add | Edit |
| --- | --- |
| A parameter to a panel, or a new panel | `config/panels.yaml` (candidate names, label, unit, range, enable switch, warning) |
| A named camera profile or gain set | Save it from the page, or `config/profiles.yaml` (stock, in git) |
| A mission, or a parameter of a mission | `asv_bringup/config/missions/<id>.yaml` (README there) |
| A course (geofence, task hints) | `asv_bringup/config/course/<name>.yaml` |
| Something the System view can start | `config/processes.yaml` |
| A recording preset | `config/record_presets.yaml` |
| Telemetry from a new node before its message exists | publish `std_msgs/String` `{"key": "...", "value": {...}}` on `/console/telemetry` (keys below) |

Every node parameter appears in the Tune view by itself: the console reads names, types,
ranges and descriptions from the node (conventions section 6: every parameter is declared).

## Telemetry keys

Converters (`ros/convert.py`) and the simulator (`core/sim.py`) produce these dicts; verdicts
and views read them. Angles in degrees, compass headings clockwise from north.

| Key | Source | Fields |
| --- | --- | --- |
| `imu` | `/vn200/imu` | roll_deg, pitch_deg, yaw_deg (compass, display only), gx gy gz (deg/s), ax ay az |
| `imu.status` | `/vn200/status` | link, ins_mode, imu_hz, gravity_deg, temp_c, errors, clock_ppm, host_minus_gnss_ms, ... |
| `imu.mag` | `/vn200/mag` | bx by bz, b_ut, heading_deg (tilt-compensated with the newest roll/pitch) |
| `gnss.fix` | `/um982/fix` | lat, lon, alt, status, sig_e, sig_n, sig_u |
| `gnss.heading` | `/um982/heading` | heading_deg, sd_deg, baseline_m, valid, reason, sol_type |
| `gnss.vel` | `/um982/velocity` | ve, vn, vu, speed, course_deg |
| `gnss.status` | `/um982/status` | link, position_type, sats_used/tracked, lat/lon/hgt_sd, heading_valid, heading_invalid_reason, host_minus_gnss_ms, time_fine, rates |
| `cam.status` | `/oak/status` | level, message, link, restarts, outages, chip_c, streams[] |
| `detections` | `/perception/detections` (vision_msgs/Detection2DArray) | items[]: cls, conf, x y w h (normalized), bearing_deg (from camera_info), range_m |
| `mission` | `/mission/status`, RunMission feedback | state, mission, run_id, task, node, elapsed_s, budget_s, message, tasks[] |
| `mav.state`, `mav.battery` | MAVROS | connected, armed, mode; voltage, current, percent |
| `diag` | `/diagnostics` | newest status per name |
| `tracks` | planned tracker (T-506) via `/console/telemetry` | items[]: id, cls, e, n (or lat, lon), sd, conf, confirmed, colour |
| `plan.path` | planner (T-601) | points: [[e, n], ...] |
| `control.gate` | actuator gate (T-203) | active, latched, reason, source |
| `safety.estop` | safety MCU bridge (T-106) | engaged, source |
| `loc.health` | localization monitor (T-303) | state (OK / DEGRADED / LOST), detail |
| `sys`, `rec` | the console itself | Jetson load, heat, memory, disk; recorder state |
| `odom` | `/odometry/local` | x, y (odom, ENU), yaw (rad ENU), u, v, r, frame; e, n, yaw_deg (compass) |
| `guidance` | `/guidance/status` | mode, goal_id, lock, lock_reason, position_error, heading_error_deg, margin, inside, overpowered, max_excursion, excursions, time_outside, target {x, y, yaw}, hold_position, hold_heading |
| `control` | `/control/status` | mode, position_error, heading_error_deg, disturbance [N, N, N m body], thrust_used, saturated, locked, wave_filter, shadow |
| `control.cmd` | `/control/command` (10 Hz of 50) | surge, sway, yaw (-1..1), wrench, saturated, shadow |
| `auto_hold` | `/guidance/auto_hold/status` | enabled, engaged, state, reason, holding, yielded_to |
| `features` | `/system/features` | profile, items {name: state, status, reason, holders} |

## Interfaces

Subscribes (topic names are parameters `topics.<key>`): the table above, `/rosout`, and the
colour and depth (`/oak/stereo/image_raw`) images **only while a browser shows them**. Colour
is the first of `topics.colour` (`/oak/rgb/image_decoded`, the H.265 boat mode) and
`colour_fallbacks` (`/oak/rgb/image_raw`, the camera started with `rgb:=raw`) that delivers
frames. Publishes nothing on the boat (`/sim/push` exists only on a simulated boat, profile
sim). Hold view (T-413): subscribes the hold rows of the table and `/system/events`; leases
features from the feature manager (`/system/features/{acquire,renew,release}`, holder
`console`), sends `/guidance/hold` (`asv_interfaces/HoldPosition`, use_current), calls
`/guidance/auto_hold/enable` (std_srvs/SetBool). Calls: `<node>/{list,describe,get,set}_parameters`,
`/oak/stop_driver` + `/oak/start_driver` (std_srvs/Trigger), action `/mission/run`
(`asv_interfaces/RunMission`), `/mission/abort` and `/mission/release_run_start` (Trigger).
While a video records: `topics.colour_encoded` (`/oak/rgb/image_raw/ffmpeg`,
`ffmpeg_image_transport_msgs/FFMPEGPacket`, QoS reliability copied from the camera), or the
colour image when re-encoding.

Vehicle view (T-414): MAVLink to the Pixhawk itself, not through ROS (MAVROS's parameter
plugin is off, C-018): `pixhawk_tools.autopilot.AutopilotLink` on MAVROS's tools endpoint
(`udpout:127.0.0.1:14561`, ardupilot_link.yaml) or, with MAVROS stopped, the USB port if nobody
holds it (`autopilot_url`, default `auto`); system 245, component 195. Open only while a browser
shows the view (`vehicle_watch` every 4 s, closed 20 s after), never while the boat is
autonomous. Reads and writes the mapping parameters, reboots, sends MAV_CMD_DO_MOTOR_TEST.
Files: `vehicle_dir` (`~/asv_data/vehicle`): `active.yaml`, `saved/<name>.yaml`,
`history/<time>.yaml` (the previous active mapping at each Apply, last 30).
Operations: `vehicle_watch`, `vehicle_status`, `vehicle_saved` (read); `vehicle_read`,
`vehicle_edit`, `vehicle_take_pixhawk`, `vehicle_revert`, `vehicle_reset`, `vehicle_clear`,
`vehicle_observe`, `vehicle_use_fix`, `vehicle_forget`, `vehicle_detect`, `vehicle_save`,
`vehicle_load`, `vehicle_delete` (shore: lease, change only the console); `vehicle_apply`,
`vehicle_spin` (operate); `vehicle_stop` (abort); `sim_rc` (simulator only).

HTTP (port 8090): `/` the page; `/api/events` (Server-Sent Events: hello, state 5 Hz, hold
5 Hz, vehicle 5 Hz while the view is open, map 1 Hz, series, nodes, diag, missions, course,
log, audit, ping 1 Hz); `POST /api/op`
(`{op, client, ...}` -> `{ok, msg, data}`); `/api/stream.mjpg?view=&w=&fps=`;
`/api/frame.jpg`; `/api/depth?u=&v=`; `/api/download?what=params|audit`; `/api/video?file=&dl=1`
(a recorded video, streamed in 1 MB chunks, Range requests so a browser can seek).

## Bring-up on the Jetson (each step with its exit check)

1. **Build**: `colcon build --symlink-install --packages-up-to asv_console`; `colcon test
   --packages-select asv_console` -> 0 failures.
2. **Console alone**: `ros2 launch asv_bringup console.launch.py`; open
   `http://<jetson-ip>:8090` from the laptop -> page loads, link shows `link 0.x s`, tiles
   mostly *not running*, Jetson tile shows CPU and temperature.
3. **Sensors**: System view -> Start *All sensors* (or start them as usual) -> GNSS, IMU,
   camera and clock tiles leave *not running*; Nav view numbers move; the rates in System ->
   Console inputs: imu ~200 Hz, gnss.fix 10 Hz, cam.status 1 Hz.
4. **Camera**: camera in its normal H.265 mode (`oak.launch.py`, no `rgb:=raw`, no decoder) ->
   Camera view shows the picture within ~2 s (decoded by the console); with `rgb:=raw` too;
   hover a textured surface at a tape-measured distance -> depth within the C-009 table.
5. **Parameters**: Take control; Camera view -> apply `bright_noon`, then `as_shipped` -> the
   picture darkens and returns; Tune -> `/oak` -> *changed* rows; Export changed downloads YAML.
6. **Run lock**: System -> competition mode on; Missions -> any mission; with the executive
   not built yet the start is refused with "no mission executive (T-701)". (Full check with T-701.)
7. **Two browsers**: phone and laptop both open; only the one with control can change things;
   closing the controlling laptop frees control within 10 s.
8. **Video**: camera in H.265 mode, Camera view -> 30 s -> *● Record video* -> red **● REC** in
   the header and on the picture; the Record view lists the `.mp4`: 1920 x 1200, ~30 s, ~75 MB,
   "camera"; it plays in VLC (and in a browser where the laptop decodes HEVC). Unplug the camera
   for a few seconds during a recording: the video keeps its length, the gap is a frozen frame,
   the list says "camera stream interrupted". Then `rgb:=raw`: the same button records a
   1280 px, 15 fps copy ("re-encoded"); note the Jetson tile's CPU while it runs.

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| Page loads, *link lost* | The console stopped, or the laptop left the boat's network. The boat keeps running. |
| Camera view says NO CAMERA | The line under it says why. *No image publisher on ...*: the camera is not running (`ros2 topic list | grep oak`). *The camera's H.265: ...*: the console's decoder could not start (`ffmpeg` missing: `sudo apt install ffmpeg`; keyframes without stream headers). A source that stays silent is given up after 4 s and the next one tried. |
| Tile *not running* although the driver runs | Topic name differs: set `topics.<key>`; check System -> Console inputs. |
| Mission start refused: no mission executive | T-701 not built yet; the console only checks and prepares until then. |
| Parameter refused | The node's own answer is shown: range, read-only (driver parameters are read at start), or type. |
| System view shows a driver *stopped* although it runs from a terminal | A node name in `processes.yaml` differs from the launch file: names are full names (`/vn200/vn200`, namespace then name). `test_core.py` checks them against `asv_bringup/launch`. |
| Start refused: *already running, started outside the console* | The driver runs from a terminal or systemd. Stop it there, or leave it: the console reads its data either way. |
| Camera restart fails | The driver's services are `stop_driver` / `start_driver` (depthai_ros_driver_v3); another version: set `camera_stop_service` / `camera_start_service`. |
| *Manual white balance* refused, or a profile says it left it | depthai declares `rgb.r_whitebalance` only when manual white balance is on at camera start; switching it on later would apply an uninitialised value. To pin white balance from the console: set `r_set_man_whitebalance: true` and `r_whitebalance` in `oak.yaml`, restart the camera. |
| No brightness / contrast / saturation slider | depthai_ros_driver_v3 has none at runtime. Brightness of the image = exposure (Exposure panel); the display brightness slider changes only what you see. |
| Video says "re-encoded" although the camera runs H.265 | The reason is in the list's tooltip and the `.json`: no publisher on `topics.colour_encoded` (`ros2 topic list | grep ffmpeg`), no keyframe within 3 s, or keyframes without stream headers. The video is still recorded. |
| Video "camera stream interrupted" | The camera stopped sending (restart, unplug, USB reset); the video keeps its real length with a frozen frame there, and resumes at the next keyframe. The `.json` lists each gap. |
| Video stays `.h265`, not `.mp4` | `ffmpeg` missing (`sudo apt install ffmpeg`, a package dependency) or the conversion failed (reason in the video's `.json`). VLC plays `.h265`; `ffmpeg -framerate 30 -i x.h265 -c copy x.mp4` converts it. |
| *Play* shows nothing for a camera video | The browser cannot decode H.265 on that laptop: *Download* and open it in VLC. Re-encoded videos are H.264 and play anywhere. |
| A button needs several clicks | Fixed (E-023): pull and restart the console, then reload the page (Ctrl+Shift+R). |
| The rail ends before Vehicle (or Logs, Record) on a laptop | Fixed (E-039): pull, reload (Ctrl+Shift+R). On a short window the rail compacts, then scrolls (a shade at its edge says more is there). Keys `1`-`9`, `0`, `-` always work, and so does `#vehicle` in the address. |
| Many browsers make the Jetson busy | Each camera view costs one JPEG render per period, shared by all browsers; lower `max_fps` or the stream width. |
| Vehicle view: *no autopilot: udpout:127.0.0.1:14561: no heartbeat* | MAVROS is not running (`ros2 launch asv_bringup mavros.launch.py`), or `pixhawk_probe` is using the tools endpoint at the same time (it answers whoever sent last): stop the probe. With MAVROS stopped the panel opens the USB port itself if nobody holds it (`practice_mode.py` does). |
| Spin refused: *the Pixhawk is ARMED* | Disarm with the arm switch. A motor test would take over a driven boat, so the panel never starts one on an armed Pixhawk. |
| Spin: *motor test failed: Motor Test: Safety switch* / *RC not calibrated* / *PreArm: ...* | The Pixhawk refused to arm for the test: press the safety switch (or `BRD_SAFETY_DEFLT 0`), do the radio calibration, or fix what the PreArm message names. |
| Two thrusters spin at once | A second motor test sent while one runs leaves the first motor running (SITL); the panel waits for each test's end plus 0.8 s. Another tool (Mission Planner's motor test) may be the cause: use one tool at a time. |
| Apply: *the mapping is HALF written* | A parameter did not read back: Apply again, or Take the Pixhawk's to see what it holds. |
| After Mission Planner or a params file was loaded | Read Pixhawk: *Pixhawk differs* shows what changed. Apply puts the active mapping back; Take the Pixhawk's adopts theirs. |

## Design decisions

**Transport: our own HTTP server with Server-Sent Events and MJPEG** (C-017).

| | rosbridge + roslibjs | Foxglove Studio | Two halves (rx26: boat bridge + laptop app) | **This console** |
| --- | --- | --- | --- | --- |
| Laptop needs | a browser | app + converter for H.265 | Python on the laptop | **a browser (or phone)** |
| What the Wi-Fi can reach | every topic, publish included (`/mavros/rc/override`!) | every topic | an allowlist of operations | **an allowlist of operations, each checked on the boat** |
| Run lock, lease, audit | none | none | partly | **yes, server-side** |
| DDS over Wi-Fi (D-016) | no (websocket) | no | no | **no** |
| Dependencies | rosbridge suite | external app | none | **standard library** (as asv_viewer, C-013) |

SSE over WebSocket: one-way updates are all the page needs (commands are ordinary POSTs),
SSE reconnects by itself, and it needs no library on either side. Slow links get
latest-wins frames (state is never queued stale), logs come in order with a replay on
reconnect, and a client that falls too far behind is cut and reconnects. A 1 s ping lets the
page tell a dead link from a quiet boat.

**Detections drawn on the boat**, on the frame they came from; the browser draws only what does
not depend on one frame (heading tape, list). A browser overlay on an MJPEG stream would drift
by the stream's delay, exactly when a buoy is close.

**Parameters from the nodes themselves**, curated panels on top. A second table of ranges in
the console would go stale; panels name candidates so a driver renaming a parameter shows as
"not on this node" instead of a dead slider (depthai spells the AE limit two ways across
versions; it has no runtime brightness, which the panel says). The console never rewrites a
commented config file: it exports YAML to merge by hand, and saves profiles to its own file.

**The colour source is chosen by what delivers frames** (`core/image_source.py`). A fixed
topic showed nothing when the camera ran raw (`/oak/rgb/image_raw`) while the bench viewer
showed it (it picks its topic from the launch mode). Alternatives: one more parameter to set
per camera mode (forgotten at the lake), or a camera-mode argument for the console (a second
place to keep in step with `oak.launch.py`). A publisher is not proof of frames: a decoder
started in raw mode publishes nothing on `/oak/rgb/image_decoded`. So the console ranks the
candidates, gives one up after 4 s of silence, retries it only when its publisher restarts
(never on a timer, which would black out a working picture), and moves up as soon as a better
source appears. The reason is printed under NO CAMERA.

**The console decodes the camera's H.265 itself** (`core/stream_decode.py`, E-027). In the boat
mode the camera sends only H.265 packets; the console showed a picture only when a separate
decoder node ran (`viewer:=true` or `decoder:=true`), and black otherwise. Alternatives: keep
requiring the node (forgotten, black screen); decode in the console's Python with PyAV (new
dependency, decoding competes with the console's own threads). Chosen: an `ffmpeg` process
fed the packets through a pipe (no GIL, its own threads, `ffmpeg` already a dependency),
scaled to 1280 px and 15 fps inside ffmpeg, started at a keyframe with headers, only while a
page shows the camera; a full queue drops to the next keyframe (never falls behind, never a
smeared picture); a dead ffmpeg restarts at the next keyframe. `-analyzeduration 0` means "the
default" (5 s) to ffmpeg: measured 1.7 s to the first frame; `-probesize 32 -analyzeduration 1`
gives 0.2 s. Cost measured in the sandbox (x86): ~60 % of one core for 1920 x 1200 x 30.

**Camera video: the camera's own H.265, timed as it arrived; re-encode only without it**
(`core/video.py`). A rosbag of the camera topic is not a video anyone can open. Decoding and
re-encoding on the Jetson costs several CPU cores at 1920 x 1200 x 30 (the Orin Nano has no
hardware video encoder) and loses quality twice. The camera already encodes H.265 (20 Mbit/s,
a keyframe a second): its packets are written as they are (full resolution and rate, what the
detector sees, D-009). How they become an `.mp4` was decided by test (E-028): writing an
elementary stream and converting it at the end at one frame rate made a camera dropout vanish
(12 s asked, 8.7 s file); instead the packets go live into `ffmpeg -c copy` with each frame's
arrival time (`-use_wallclock_as_timestamps`), writing fragmented MP4 (plays if cut off), so a
dropout stays a frozen frame and the length is right. A backup `.h265` is written beside it and
used only if that ffmpeg fails. The file starts at a keyframe with its stream headers, and after
any gap in the stream (camera restart, packets lost while ROS re-discovers it) the recorder
waits for the next keyframe again: no broken frames. Packets are handled strictly in order (a
mutually exclusive callback group: the console's shared group is reentrant, and two packets
handled at once reached the file swapped). Picture and video share one subscription, so a
recording joins a stream already flowing (first frame 0.7 s after the click with the camera
view open). In raw mode the driver's image_transport also advertises `image_raw/ffmpeg`, an
encoder inside the camera driver that starts when someone subscribes: never used (E-024).
Without H.265 the newest frame is piped at a fixed rate to `ffmpeg` (libx264, 2 threads,
fragmented MP4), 1280 px / 15 fps. The page has no choices beyond length and label: the method
follows the camera's mode, and a fallback is information, not an error. A video is not a bag:
for data, record a bag.

**Missions are files.** The console reads the manifest, renders its typed parameters, runs the
preflight, and sends one fully resolved `RunMission` goal; the executive (T-701) never parses
YAML. A new mission or parameter is a YAML edit.

**A simulator inside the package** (`core/sim.py`): the same Backend interface as the boat, so
every view and rule is tested without ROS (`test_app_sim.py`), the page can be learned and
rehearsed on any laptop, and faults can be practised. It is a console fixture, not a vehicle
simulator: the stack's own simulators (`vn200_sim.py`, `um982_sim.py`, `fake_oak`) stay the
reference for the drivers, and the ROS node is checked against them.

**Device ownership from the ROS graph, by an explicit device map.** The console's own process
table cannot see a driver started from a terminal, so the start check also asks the graph.
Inferring "device busy" from each process's node list was the alternative; it is ambiguous
(`/robot_state_publisher` comes up under several launch files, so one launch would block
unrelated starts). One line per device naming the node that holds it is exact. The registry's
names are tested against the launch files, because the simulator was written from the same
assumption as the registry and could not catch a wrong name (E-019).

**Panels never rebuild under the operator's hand** (`ui.held`, E-023). Panels that follow the
boat re-render on state frames (5 Hz). A button replaced between press and release never gets
the click, and a dropdown replaced while open closes: the first video button lost 3 of 4
human-speed clicks, and *Take control*, *Abort* and *Start recording* were built the same way.
So a panel is not rebuilt while a pointer is held inside it or one of its fields has focus;
controls that change every frame (video countdown, progress bar) are built once and updated
in place; the header's control button is rebuilt only when control changes hands. Automated
browser checks press and release with a human gap (150 ms), not an instant click.

**Hold from the console: a task with a lease, not a joystick** (C-022, T-413). Apon asked for
the hold features as console buttons to test by hand before missions use them.

| | Setpoints or thrust from the page | Ask auto-hold to hold now | **A station_keep lease + one hold goal (holder `console`)** |
| --- | --- | --- | --- |
| What the Wi-Fi carries | a stream of commands: driving by laptop (handbook 5.3 discourages it) | one request | **one request; guidance holds on the boat** |
| Margin, heading lock, re-anchor | rebuilt in the page, or missing | yes | **yes: the same guidance code as a mission** |
| Priority against tasks and auto-hold | new rules | auto-hold's rules get a second meaning | **the feature manager's leases: auto-hold yields by itself; a task's goal ends the console's** |
| Tests what missions will use | no | partly | **yes: the lease and the HoldPosition action** |
| Console dies | thrust stops mid-command | holds on | **lease expires after its ttl: guidance stops, the boat goes neutral** |

Link loss does not stop a console hold (autonomy never depends on the Wi-Fi), so every hold
has a time limit (`hold_max_s`). Competition mode refuses console holds outright rather than
only during a run: a hold the operator started becomes autonomy the run lock would then forbid
the operator to stop from the console. `hold_stop` is an abort-class operation.

**The laptop simulator holds with the boat's own code.** When `asv_sim`, `asv_guidance` and
`asv_control` import (a source checkout or a sourced workspace), a hold or push there runs
`asv_sim.core.closed_loop.Loop`: the same reference generator, DP controller and boat model the
ROS nodes use, and the real auto-hold policy. A toy model would have shown margin events that
the boat never makes. Without the cores, hold and push are refused with the reason.

**The vehicle mapping: one file, one writer, compared with the Pixhawk** (D-027, T-414).

| | Pixhawk parameters only (Mission Planner screens) | A file only (nodes trust it) | **A file written only by this view + the Pixhawk's parameters written from it and compared** |
| --- | --- | --- | --- |
| How it went wrong before | any tool, any params file, any calibration changes it silently | the Pixhawk does something else and nobody sees | **every write is Apply (read back); a Read shows any drift; the probe reports it** |
| Programs that need the channels | must read parameters at start (MAVROS's param plugin is off, C-018) | read the file | **read the file; the gate (T-203) also checks the Pixhawk before it engages** |
| Simulators | need their own copy | read the file | **read the file (pixhawk_sim `--vehicle`)** |
| Proof the hull matches | none | none | **a spin-check per thruster, kept until its output or direction changes** |

**A thruster's number is its corner; the panel sets its output pin.** ArduPilot's OmniX mixer
gives each motor number fixed factors (AP_MotorsUGV.cpp: Motor 1 is front right, ...), so a
"number" set per thruster is either the same thing as the corner or a mixing error. What really
gets mixed up is which ESC sits on which output pin, and its direction: those are what the panel
edits (setting a pin another thruster uses swaps the two), with a free label for the team's own
names. The spin test checks it against the hull, and four answers solve any of the 24 wirings x
16 direction sets (`asv_common/test/test_vehicle.py`).

**Spin test = ArduPilot's Motor Test, from the console** (C-023, changes C-017/C-022 rule 3).
Alternatives: RC overrides from the console (a second writer of `/mavros/rc/override`, against
conventions section 8, and it only moves sticks, not one thruster); `MAV_CMD_DO_SET_SERVO`
(refused on outputs with a function, no timeout of its own); Mission Planner's Motor Test page
(same command, but a second tool on the link and nobody records the answer). Motor Test drives
one motor function by number, arms for its time and stops by itself even if the console dies;
the panel adds the rules above. Facts it relies on, from ArduPilot Rover 4.7.3 SITL
(`pixhawk_tools/test/sitl_vehicle.py`, 20/20): the right output moves, `SERVOn_REVERSED`
applies in percent mode, a stop with timeout 0 ends it, a **disarm does not**, and a **second
test sent while one runs leaves the first motor running**, so the panel times each test on its
own clock and waits 0.8 s after its end. It also refuses an armed Pixhawk: ArduPilot would start
a motor test on an armed, driven boat.

**Reversal: sticks on the Pixhawk, switches on the transmitter.** `RCn_REVERSED` reverses the
Jetson's overrides too (RC_Channel::update applies it after the override), so a stick reversed
on the Pixhawk is recorded in the mapping and the gate reverses its commands the same way
(`stick_pwm`). Switches would need `RC_OPTIONS` bit 7 on the ArduPilot side while
`control_switch.lua` reads them as raw PWM: the two would disagree about who drives. So the panel
refuses switch reversal and shows the switch's live meaning instead.

**The Pixhawk link is the console's own, not a ROS service.** A `pixhawk_config` node owning
the link (PLAN.md feature 3) would let the gate ask it too; it costs a node, interfaces and a
second place for the rules, and the console still has to show live sticks. The link code lives
in pixhawk_tools (`autopilot.py`), ROS-free, so such a node can wrap it later without changing
the panel. Its cost: one tool at a time on the tools endpoint (the probe), which the
troubleshooting row and the 20 s idle close handle.

**Detect** learns a function's channel from a deliberate move (the channel that moved most,
twice as far as any other, held 0.8 s) and its direction from the move's sign. Wiggle-and-watch
is how the wiring is checked anyway; typing channel numbers is how it went wrong.

**Vanilla ES modules, no build step**: the page loads from the boat with no internet at the
lake, nothing to compile on the Jetson, readable in five years. Local fonts only (DIN-family
stack with tabular figures).

## Tests

```bash
colcon test --packages-select asv_console && colcon test-result --verbose
# or without ROS:
cd src/asv_console && python3 -m pytest test -q
```

`test_core.py`: telemetry freshness and rates, every verdict level, strict parameter types,
ranges, read-only, export, panels with candidates, camera panels against the parameter names
on the Jetson, switches refused without their value, profile layering, mission validation and
overrides, preflight, lease expiry and takeover, run lock in both modes, audit file, event
hub (latest-wins, replay, cut-off), process protection and device conflicts (incl. outside
the console, registry names against the launch files), recorder metadata, colour source
choice (H.265, raw, idle decoder, restarts, all silent). `test_app_sim.py`: the HTTP API against the simulator (page, path traversal,
event stream, camera views, depth, lease, parameter refusals, profiles, export, the whole
mission flow with preflight, competition-mode run lock and audit). `test_convert.py`: the ROS
converters with plain objects (quaternions, tilt-compensated magnetic heading, sigmas, NaN,
detection bearings, diagnostics). `test_video.py`: both video paths against a real H.265
stream cut into per-frame packets like the driver's (joins mid-GOP, starts at a keyframe, 30 fps
out; keyframes without headers -> re-encode; raw mode; refusals, cancel, no picture, file names),
and over HTTP against the simulator (lease, one at a time, camera settings in the `.json`,
Range requests, delete); a camera dropout mid-recording (resumes at a keyframe, real length,
no decoder errors) and a live writer that dies (rebuilt from the backup).
`test_hold.py`: the console hold runner against a fake port (start, re-anchor under one lease,
a goal ending by itself releases the lease, refusals leave nothing held, release while
leasing, time limit), request rules, readiness lines, the converters, and through the app
against the laptop simulator with the real cores (lease needed, push leaves the 1 m margin and
comes back, mission and competition mode refused while holding, result, auto-hold yields and
resumes, competition mode refuses, push limits). The ROS path end to end is section 8 of
`asv_bringup/test/sim_e2e.py`.
`test_stream_decode.py`: the console's H.265 decoder (from mid-GOP, at the asked rate; killed
and restarted; overload drops to keyframes; no headers; wrong codec).
`test_vehicle_panel.py`: the Vehicle view's runner on the simulated Pixhawk with a hull wired
wrong on purpose: Read, Apply (refused without the power-off tick), four spins answered from the
hull, the solved fix, Apply, four spins all confirmed and stamped in `active.yaml`, history;
every spin guard (competition mode, hold, a moving task, mission, gate, autonomy, limits, one at
a time, an unanswered spin, armed); the 0.8 s gap and why (both motors run on overlap); Detect
for a reversed stick, a stick on another channel and a switch read backwards; edit swaps and
refusals; save, load, reset, delete; the link closing when unwatched or autonomous; and the
console operations with their classes (watch without a lease, edit needs one, competition mode
refuses a spin, a hold is refused during a spin). The link itself: `pixhawk_tools/test/
test_autopilot.py` against pixhawk_sim; against ArduPilot: `sitl_vehicle.py`.
