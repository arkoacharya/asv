# asv_console

The operator console: one page in any browser on the boat's network to watch, tune and run
the boat. Camera with detections and the heading tape, chart, navigation, missions with a
preflight, every parameter of every node, processes, recordings and logs.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| sim-verified (tests; ROS node against the sensor simulators; Hold view against the sim stack, sim_e2e.py section 8) | 1+ (grows every phase) | T-112, T-413 | Python + HTML/JS | its own process on the Jetson |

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
free for any number of browsers (laptop, phone, a judge's tablet). Keys 1-9 and 0 switch views.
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
   Release, the RC takeover and the e-stop.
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
| Thruster outputs mapped to corners on the hull (PLAN.md feature 3) | saved params, unverified | each motor test spins the corner it names |
| Actuator gate (T-203) | not started | `/control/autonomy_engaged` true only with the takeover released |
| Odometry from the VN-200 and UM982 (PLAN.md feature 1) | not built | `/odometry/local` at 50 Hz, Odometry row green |
| Feature statuses allowed by the profile | hold_fast and guidance are sim-verified: refused by profile boat | start with `boat.launch.py profile:=bench` for the shadow test |

The test, in that order: (1) **shadow**, thrusters unpowered: profile bench, Hold here, push
the hull by hand, see the distance and the controller's push and inputs answer (the view says
SHADOW: nothing is sent); (2) **live** in the water once the gate exists: Hold here with the
RC transmitter in hand, push on the hull away from the thrusters, Release or take over.
Keep hands and lines clear of the T200 propellers.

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

HTTP (port 8090): `/` the page; `/api/events` (Server-Sent Events: hello, state 5 Hz, hold
5 Hz, map 1 Hz, series, nodes, diag, missions, course, log, audit, ping 1 Hz); `POST /api/op`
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
| Many browsers make the Jetson busy | Each camera view costs one JPEG render per period, shared by all browsers; lower `max_fps` or the stream width. |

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

**Picture at once: the last GOP is cached** (`GopCache`, D-027). Started only when a page asks,
the decoder had to wait for the camera's next keyframe (up to 1 s at `frame_freq` 30), so the
picture took up to 1.2 s to appear. Alternatives: decode all the time (~0.6 core forever,
for a view nobody may open); keyframes every 0.25 s (4x the keyframe bitrate on the camera,
worse picture at the same 20 Mbit/s). Chosen: the console always keeps the camera's packets
since the last keyframe (no decoding; ~2.5 MB) and the stream headers it has seen, and starts a
decoder from them: replay and live packets pass under one lock, none lost or doubled. A cache
older than 2 s is not replayed (an old picture must not look live). Only while the packets are
the camera's own H.265: in raw mode a subscription to `/ffmpeg` would start the driver's CPU
encoder (E-024). Measured with the real console node and a stand-in camera publishing real
1920 x 1200 H.265 at 30 Hz, a keyframe per second, view opened 8 times at different points of the
GOP: first newly decoded picture median 0.32 s, max 0.43 s (was 0.74 s, max 1.22 s). The reconcile
timer that starts the decoder runs every 0.25 s (was 0.5 s).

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
choice (H.265, raw, idle decoder, restarts, all silent). `test_stream_decode.py` also: the GOP cache
(picture < 0.35 s after a mid-GOP open vs > 0.8 s live-only; headers sent once; no packet lost or
doubled at attach; no stale replay). `test_app_sim.py`: the HTTP API against the simulator (page, path traversal,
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
