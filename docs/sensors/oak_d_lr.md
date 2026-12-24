# OAK-D LR integration

The OAK-D LR gives the boat **colour images for detection** (1920x1200, 30 Hz, encoded to
H.265 on the camera) and **stereo depth aligned to the colour image** (1920x1200, 10 Hz,
15 cm baseline) for ranging buoys under ~15 m. Its IMU and its neural engine are not used:
the VN-200 is the IMU, and detection runs on the Orin GPU (see the architecture).

What runs:

| Piece | Where | Job |
| --- | --- | --- |
| `depthai_ros_driver_v3` (Luxonis), node `oak` | apt, run by `component_runner` | Device, pipeline, H.265, stereo, camera_info, timestamps |
| `component_runner` | `src/asv_drivers/component_runner` | Runs one component per process on a multi-threaded executor; respawn-safe |
| `camera_monitor`, node `oak_monitor` | `src/asv_drivers/oak_tools` | Rates, gaps, latency, temperature -> `/oak/status` + diagnostics; restarts a stuck driver |
| `horizon_ae`, node `oak_horizon_ae` | `oak_tools` | Keeps auto-exposure metering on the water band below the live horizon |
| `oak_probe` | `oak_tools` (`scripts/oak_probe.sh`) | Bench test with no ROS: identity, calibration, rates, latency, depth accuracy, PASS/FAIL |
| `fake_oak` | `oak_tools` | Simulated camera: same topics, renders buoys on water from the boat's attitude |
| `oak.launch.py`, `sensors.launch.py` | `src/asv_bringup/launch` | OAK alone, or every integrated sensor with one robot description; `sim:=true` |
| `setup_oak_host.sh`, `99-asv-oak.rules` | `scripts/`, `asv_bringup/udev` | udev rule, USB autosuspend off, probe venv |

## At competition (D-027)

One setup, no choices on the day:

- **Colour as H.265, encoded on the camera** (`oak.launch.py`, default `rgb:=h265`). 2.5 MB/s
  over USB instead of ~150, nothing for the Jetson to convert, the lowest delay we measured
  (39 ms capture -> ROS, against 81 ms in raw mode), and the log is exactly what the detector
  sees. Raw mode (`rgb:=raw`) is for bench data captures only.
- **USB at 5 Gbps** (`i_usb_speed: SUPER`): 8x the bandwidth this needs; more signal margin
  than 10 Gbps through the dev kit's internal hub. Short USB 3 cable, straight into the
  Jetson, strain-relieved so the hull's vibration cannot work it loose.
- **One recovery path:** after a camera crash the driver reopens it on its own; depthai's 10 s
  reconnect is off and `camera_monitor` only steps in after 25 s (a hung driver).
- **Console picture at once:** it keeps the last second of the camera's packets and starts its
  decoder from them: live picture ~0.3 s after opening the camera view (was up to 1.2 s).
- **When it drops:** `./scripts/oak_doctor.sh --soak 10` and send the file it writes.

## Topics and frames

| Topic | Type | Rate | Notes |
| --- | --- | --- | --- |
| `/oak/rgb/image_raw/ffmpeg` | `ffmpeg_image_transport_msgs/FFMPEGPacket` | 30 Hz | H.265, 1920x1200, keyframe every second. `rgb:=raw` publishes `/oak/rgb/image_raw` (bgr8) instead |
| `/oak/rgb/camera_info` | `sensor_msgs/CameraInfo` | 30 Hz | One per frame. Image is undistorted on the camera: K only, D = 0 |
| `/oak/stereo/image_raw` | `sensor_msgs/Image` 16UC1 | 10 Hz | Depth in mm along the optical axis, aligned to colour, 0 = invalid |
| `/oak/stereo/camera_info` | `sensor_msgs/CameraInfo` | 10 Hz | Colour camera's intrinsics at 1920x1200 (depth is aligned to colour) |
| `/oak/status` | `asv_interfaces/CameraStatus` | 1 Hz | link state, level, per-stream rate/gap/latency, chip temperature, restarts |
| `/oak_horizon_ae/region` | `sensor_msgs/RegionOfInterest` | 2 Hz | Current exposure band, sensor pixels |
| `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz | `oak: sys_logger` (driver), `oak_monitor: streams / timing / device` |

Depth images are stamped at the **middle of their exposure** in ROS time; colour (H.265)
with the device's default capture time, because the driver's exposure-offset option crashes
on encoded frames (E-009; at most 1.5 ms off with the 3 ms exposure cap). Frame
`oak_rgb_camera_optical_frame` (depth too, because it is aligned to colour). Frames come
from the URDF only: `base_link -> oak_link -> oak_{rgb,left,right}_camera_frame ->
..._camera_optical_frame`, mounting from `extrinsics.yaml`.

## Bring-up, step by step

Each step has an exit check. Do not move on until it passes.

### 0. Without hardware (any Ubuntu 24.04 machine)

```bash
cd ~/asv
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y     # pulls ros-jazzy-depthai-ros-driver-v3 etc.
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select oak_tools && colcon test-result --verbose
python3 src/asv_drivers/oak_tools/test/sim_integration.py
ros2 launch asv_bringup sensors.launch.py sim:=true rviz:=true
```

Exit: tests pass; `sim_integration.py` ends `RESULT: PASS`; in RViz the colour panel shows
red buoys on the left and green on the right, the horizon rocks in step with the hull model
(the VN-200 simulator drives both), and the two yellow lines (the exposure band) follow
the water.

### 1. Host setup (once per computer)

Plug the camera **straight into a USB 3 port of the Jetson** (not a hub, not a long passive
cable), then:

```bash
sudo ./scripts/setup_oak_host.sh
```

It installs the udev rule, turns USB autosuspend off for the camera, creates
`/opt/asv/oak-venv` (depthai + numpy, for the probe) and prints what it sees. Exit: a line
like `2-1: 2485 at 5000 Mbit/s`. 5000 is USB 3; 480 means USB 2: change cable or port.

### 2. Bench check, no ROS

```bash
./scripts/oak_probe.sh --list
./scripts/oak_probe.sh --save /tmp/oak
```

Exit: `RESULT: PASS`. The probe runs the boat's pipeline for 20 s and checks:

| Check | Pass |
| --- | --- |
| link | USB SUPER/SUPER_PLUS, or Ethernet (PoE variant) |
| sensors | CAM_A/B/C all AR0234 |
| baselines | B-C 15 cm, A-B 10 cm, A-C 5 cm, each within 0.5 cm |
| intrinsics | fx = fy within 2 %, principal point near the centre; HFOV printed (~82 deg standard lens) |
| colour / depth rate | at least 90 % of 30 / 10 fps, under 1 % dropped |
| latency | colour p95 under 150 ms; depth p95 under 220 ms (fails above 300 ms: stereo engine saturated, E-007) |
| chip temperature | under 85 C |

Then the **depth accuracy test**: tape a flat, textured target (cardboard with printed
text) square to the camera, centred in view, and measure from the front glass:

```bash
./scripts/oak_probe.sh --target-distance 3.0
./scripts/oak_probe.sh --target-distance 8.0 --save /tmp/oak8
```

Exit: `[PASS] target depth` at both distances. Open `/tmp/oak8/depth_overlay.ppm`: the
colour-coded depth must sit exactly on the objects in the colour image. If edges are offset,
depth is not aligned to colour; stop and recalibrate. `ffplay /tmp/oak8/rgb.h265` plays
what the boat will log. `--depth-preset ROBOTICS` (or `HIGH_DETAIL`) compares presets on the
same target; the boat uses `DEFAULT` until a logged water run says otherwise.

### 3. Mount on the boat and record extrinsics

1. Mount it rigidly high at the bow, looking forward, label up, **pitched 5-8 deg down**. The
   useful view is the water: buoys 2-30 m away sit 1.2-17 deg below the horizon at 0.6 m
   height, and 57 deg of vertical view still leaves sky margin for +/-10 deg of wave pitch.
   Give it a sun hood: the IP65 body survives spray, but in direct sun it heats up and
   glare washes out the lens.
2. Measure `oak_link` (front of the centre lens) from `base_link` and write it into
   `src/asv_bringup/config/boat/extrinsics.yaml` with the tilt (`rpy: [0, 0.14, 0]` is 8 deg
   down; positive pitch looks down). Check in RViz that `oak_rgb_camera_optical_frame`'s
   blue (z) axis points forward and slightly down.
3. Tape-and-level is good enough for detection and horizon tiling, **not** for water-plane
   ranging later: at 15 m and 0.6 m height, a 0.5 deg pitch error moves the range to 12.3 m
   or 19.2 m. That cue gets an on-water calibration of camera pitch/roll against the
   VN-200 when the ranging node is built.

### 4. ROS bring-up on the Jetson

```bash
ros2 launch asv_bringup oak.launch.py            # or sensors.launch.py for everything
```

Exit checks:

```bash
ros2 topic hz /oak/rgb/camera_info                # ~30
ros2 topic hz /oak/stereo/camera_info             # ~10
ros2 topic echo /oak/status --once                # level 0, link 1, age_p50_ms ~50-110, chip < 85
ros2 topic echo /oak/stereo/camera_info --once | grep -E "width|height"   # 1920 / 1200
ros2 run tf2_ros tf2_echo base_footprint oak_rgb_camera_optical_frame
ros2 topic echo /oak_horizon_ae/region            # y_offset moves when you rock the boat
```

**Live viewer (recommended):** start the camera with `viewer:=true` and open
`http://<jetson-ip>:8080` in any browser on the same network (`hostname -I` on the Jetson
prints the address; `http://localhost:8080` on the Jetson itself). It shows colour, a depth
overlay, the depth under the cursor, the probe's centre box with its reading, and camera
health; details in `src/asv_viewer/README.md`.

```bash
ros2 launch asv_bringup oak.launch.py viewer:=true
```

With RViz instead: to look at the images from a laptop on the same network (it needs
`ros-jazzy-ffmpeg-image-transport` to decode H.265):
`ros2 run rqt_image_view rqt_image_view` and pick `/oak/rgb/image_raw` with transport
`ffmpeg`, or run the launch file with `rviz:=true` on the laptop, which starts a decoder there.

**Unplug test:** pull the USB cable for 5 s and plug it back. `/oak/status` goes to stale,
then back to streaming within ~20 s with `outages` (and maybe `restarts`) incremented. This
is the recovery path that matters on a vibrating boat.

### 5. Outdoors, on the water

- Point into the sun and away from it: buoys must be clearly coloured and the water not black.
  For comparison, `ros2 param set /oak rgb.r_set_auto_exp_region false` meters the whole
  frame (sky included) and the water darkens; set it back to `true`.
- After 30 min in the sun, `chip_temperature_c` in `/oak/status` stays under 85.
- Record 10 minutes; this becomes the first perception replay test:
  ```bash
  ros2 bag record -s mcap --storage-preset-profile zstd_fast \
    /oak/rgb/image_raw/ffmpeg /oak/rgb/camera_info /oak/stereo/image_raw /oak/stereo/camera_info \
    /oak/status /vn200/imu /tf /tf_static
  ```
  Colour costs ~2.5 MB/s; depth is the big one (~30 MB/s raw, roughly a third after zstd).

## Troubleshooting

| Symptom | Cause and fix |
| --- | --- |
| `no OAK device found` | `lsusb -d 03e7:` empty: cable or power. Present: the ROS driver (or another probe) owns it; only one process can |
| No line at all in `dmesg` when plugging in | No electrical connection: the cable. Use a short USB 3 cable with a screw lock |
| `link USB HIGH` / 480 Mbit/s | Cable, port or hub is USB 2. Colour + depth needs USB 3 |
| Picture drops, `X_LINK_ERROR` on every stream, then "Device ... has crashed" | The camera's firmware crashed (E-018). `./scripts/oak_doctor.sh --soak 10` runs the boat mode 10 min, times every crash and recovery, reads the crash dumps (firmware file/line) and packs one file to send. Exposure-window cause fixed (E-039); USB resets in its kernel-log part point at cable/USB (then Ethernet, D-027) |
| Disconnects as soon as streaming starts (X_LINK errors) | Power. The LR draws ~3-4.5 W (base 2.5-3 W, stereo and encoder up to 0.5 W each), the limit of a USB 3 port. Use a powered USB 3 hub or Y-cable; a PoE unit gets power over Ethernet |
| `Device is already booted in different process` | Another driver or probe is running: stop it |
| Colour 15 fps instead of 30 | USB 2, or the camera is overloaded (probe: device CPU). Lower `stereo.i_fps` first |
| `/oak/status` says stamps are in the future | Host clock jumped backwards, or `i_update_ros_base_time_on_ros_msg` was turned off |
| Latency p95 above 250 ms | Jetson overloaded, or the topic is being bridged over Wi-Fi |
| Depth all zero | Lens covered, very dark scene (brightness filter), or nothing within 0.5-30 m |
| Depth offset from objects in `depth_overlay.ppm` | Calibration or alignment problem: stop here, recalibrate (Luxonis calibration) |
| Water dark, sky fine | horizon_ae not running or no TF: its log says which transform is missing |
| `chip` above 85 C | Shade the camera; check airflow around it |
| RViz shows no colour image | H.265 needs decoding: `rviz:=true` starts a decoder; install `ros-jazzy-ffmpeg-image-transport` |
| Viewer/console video: "cannot record: no libx264 ... no swscale" (or any ffmpeg error) | JetPack 7.2 pins NVIDIA's reduced ffmpeg `8.0.1-nvidia1` (no GPL encoders, no pixel conversion, E-026). `./scripts/setup_ffmpeg_host.sh` checks; `sudo ./scripts/setup_ffmpeg_host.sh --fix` installs a full build and holds it; restart viewer/console |
| `rgb:=raw`: viewer colour rate far below 30 Hz (3-7 Hz), yellow note in its Record panel | ROS transport loses 6.9 MB frames: Fast DDS, or Cyclone with Ubuntu's 208 KB socket limit (E-025). Once: `sudo ./scripts/setup_dds_host.sh`, new terminal, restart camera and viewer (D-021) |
| Driver restarts in a loop | `/oak/status` message and `oak: sys_logger` diagnostics say why; run `oak_probe` with ROS stopped |

## Design decisions

Every decision below was argued against its alternatives before being chosen.

### Driver: Luxonis `depthai_ros_driver_v3`, configured, instead of our own

| Criterion | Luxonis v3 driver | Custom C++ DepthAI node | Python DepthAI node |
| --- | --- | --- | --- |
| Device boot, firmware, XLink errors, calibration -> camera_info | Done, maintained by the vendor | All ours, untestable without the camera | All ours |
| Timestamps | Host-synced device clock, mid-exposure, re-mapped to ROS time every frame (by config) | Same, by hand | Same, by hand |
| Raw colour and H.265 at the same time | No: one output per camera | Yes | Yes |
| Large images to the detector | Zero-copy possible (component) | Zero-copy | Copies through rclpy: too slow for raw 1920x1200 |
| Effort / risk | Configuration only | ~2,000 lines, tested only on the boat | Smaller, but slow on the image path |

The VN-200 got its own driver because the community one had wrong frames and poor
timestamps. Here the vendor driver is right on both counts once configured, and the device
protocol is not something we can simulate and test. What the boat needs beyond it (health,
watchdog, exposure strategy, simulation, bench test) is built around it without forking it.
Its one real gap is raw and H.265 colour at once, which the next decision makes unnecessary
for now. The Jazzy apt repository ships v3 (3.3 at the time of writing); v2 is in maintenance.

### Colour stream: H.265 on the camera, for competition (D-027)

Measured on the Jetson 2026-12-11: raw mode delivered colour at 18.5 Hz of 30 (the driver
converting and publishing 6.9 MB frames), 81 ms old; H.265 mode 39 ms (2026-11-28). The
camera crashed in both modes (E-018), so the mode does not decide stability; it decides
load, delay and what the log holds, and H.265 wins all three. The table below is the
original comparison.


| | Raw NV12 -> bgr8 | H.265 on the camera |
| --- | --- | --- |
| USB load | ~104 MB/s (USB 3 only) | ~2.5 MB/s; with depth (~30 MB/s) it even fits a 1 Gbit/s PoE link |
| Jetson CPU | NV12->BGR conversion + copies, ~25 % of a core | none |
| Log size | ~200 MB/s: cannot log | ~150 MB/min: log every run |
| Replay fidelity | Logs would need re-encoding: replay differs from live | Detector decodes the logged stream: replay is bit-identical to live |
| Detector input | Pristine | Compressed at 20 Mbit/s; small-object loss to be measured |

The architecture judges perception changes by replaying logged runs, so the log must hold
what the detector saw. H.265 makes that free, and the Orin has a hardware decoder (NVDEC)
the detector can use. Risk: compression may cost the 10-px buoys at 20 m. When the detector
exists, compare its recall on raw vs decoded frames of the same scenes (`rgb:=raw` is one
launch argument). If raw wins, the detector moves into the driver's process as a second
component and receives raw frames zero-copy, while a reduced-rate stream is logged.

### Link: USB at 5 Gbps now; Ethernet (PoE) only if the USB link itself fails (D-027)

| | USB 3, 5 Gbps (chosen) | USB 3, 10 Gbps | Ethernet, PoE 1 Gbps |
| --- | --- | --- | --- |
| Bandwidth vs need (~50 MB/s) | ~8x | ~16x | ~2x; raw colour impossible |
| Delay | lowest | lowest | higher (camera CPU runs the network stack) |
| Signal margin | good | needs Gen 2 cable, dev kit hub | best (and galvanic isolation) |
| Connector on a boat | USB-C push-in: strain relief needed | same | M12 screw lock |
| Extra hardware | none | Gen 2 cable | PoE switch or injector (also fixes Q-021) |

Evidence 2026-12-11: the kernel log showed the link clean (10 Gbps, no resets or
over-current) while the camera's firmware crashed and wrote crash dumps; extra power changed
nothing. Ethernet does not fix a firmware crash, so it waits: switch only if
`oak_doctor.sh` shows USB resets or disconnects mid-run with a good short cable.

### Resolution, rates and what they buy

Colour at full sensor resolution, because pixels on target decide detection range;
stereo at 1280x800 (the RVC2 stereo engine's comfortable size, full field of view).
Standard lens, 82 deg HFOV: f = 1104 px for colour, 736 px for stereo.

| Range | Stereo 1-sigma (sigma_d 0.2 / 0.3 / 0.4 px) | A-0 buoy width at 1920 px |
| --- | --- | --- |
| 5 m | 0.05 / 0.07 / 0.09 m | 45 px |
| 10 m | 0.18 / 0.27 / 0.36 m | 22 px |
| 15 m | 0.41 / 0.61 / 0.81 m | 15 px |
| 20 m | 0.72 / 1.09 / 1.45 m | 11 px |
| 25 m | 1.13 / 1.70 / 2.26 m | 9 px |

At the same disparity noise the 15 cm baseline has about 40 % less error than the plain
OAK-D the architecture assumed (0.27 vs 0.45 m at 10 m), so stereo stays the strongest range
cue out to ~15 m (architecture: ~12 m). A-0 buoys get ~11 px at 20 m instead of ~9.
Minimum stereo depth is 1.16 m without extended disparity; the LiDAR owns docking range.
Depth runs at **10 Hz**: ranging needs it per detection, not per frame. It was planned at
15 Hz, but the probe on our unit (2026-11-28) showed that at 1280x800 with subpixel, LR check,
post-filters and alignment to 1920x1200 the stereo engine tops out between 12 and 15 fps: at
15 it is saturated and every depth frame waits ~6 frames in its input queue (391-454 ms late,
constant). At 10 and 12 fps the latency is the engine's own ~155 ms. 10 leaves ~30 %
headroom; 960x600 at 15 fps (116 ms) was rejected because it costs ~33 % range precision.

### Stereo settings

Subpixel (3 bits): it is what turns the 15 cm baseline into range. Left-right check: removes
false matches at buoy edges. Brightness filter at 250: sun glints are saturated and match
anything. Threshold 0.5-30 m: beyond 30 m sigma exceeds 2 m. Speckle filter: isolated
wave-crest matches. Temporal filter off: it smears depth while the hull rocks. Spatial
filter off: ranging takes the median of valid pixels in each box anyway. Depth is
aligned to colour on the camera. It was meant to come out at 1280x800 (2 MB a frame) by
enabling the decimation filter at factor 1, but through the ROS driver that filter cut the
stereo engine to ~4 fps with ~2.6 s of queue (E-010, A/B table in PROJECT_MEMORY.md); with it
off, depth runs at 9.9 Hz / 234 ms and comes out at the colour size, 1920x1200 (4.6 MB a frame,
~46 MB/s). Matching still runs at 1280x800, so range precision is unchanged (C-014).

### Timestamps

Each frame's time is the camera's own clock, kept in sync with the host by DepthAI, taken
at the **middle of the exposure** and converted to ROS time **on every frame**
(`i_update_ros_base_time_on_ros_msg`). The default converts once at start-up, so when chrony
later steps or slews the clock to GNSS/PPS every camera stamp would stay off by that
amount. **Colour exception (E-009):** `i_add_exposure_offset` is off for colour, because with
on-camera H.265 the driver reads `EncodedFrame`s as `ImgFrame`s in that code path and
segfaults. Depth keeps it. Mid-exposure matters at dusk: a 20 ms exposure stamped at its end is 10 ms late,
which at 30 deg/s of yaw is 0.3 deg, about 6 px. `camera_monitor` checks the result: ages
must be positive and steady.

### Frames: the URDF owns them

The driver's own TF publishing is off. The URDF (`oak_d_lr.urdf.xacro`, mounting from
`extrinsics.yaml`) publishes the camera frames, in simulation and on the boat, so remounting
is a YAML edit and there is never a second publisher of the same transform. Frame names
follow Luxonis's (`oak_rgb_camera_optical_frame`), because the driver writes them into
every message header.

### Exposure: meter the water, not the sky

On a sunny lake the sky is 2-4x brighter than the water, so whole-frame auto-exposure
darkens exactly where the buoys are. `horizon_ae` computes, from the live attitude in TF,
the image band from 3 deg above the horizon (tops of the tall markers) to 14 deg below
it (water ~3 m away) and gives it to the camera as its auto-exposure region. It takes the
union over 3 s instead of following each wave, because the camera's exposure loop needs
several frames to settle and chasing the waves would make the brightness pump. The
exposure time is capped at 3 ms: at 25 deg/s of roll that is ~1.5 px of blur; in dim light
gain rises instead. Simulation shows the effect: `fake_oak` meters the same region.

The driver sends the camera a whole window after **each** parameter change, built from the
new value and the stored other one. So the order of the two calls matters: moving the band
down by setting the start row first briefly asks for rows past the bottom of the sensor (e.g.
700-1300 of 1200). `geometry.plan_region_update` always picks an order whose every step fits
(one of the two always does), and starts from row 0 when what the driver holds is unknown (at
start, and after a camera gap, when the driver may have restarted with its file values). The
simulator counts every window the camera would see; the old order sent 2 past the edge in 30 s
of pitching, the new one none (E-039). Whether those windows crashed the real camera is not
proven; they were sent in every run that crashed.

Alternatives considered: fixed manual exposure (fails as clouds pass), HDR modes (not
exposed by the driver), a fixed region (fails when the hull pitches 10 deg: the band moves ~200
px). A circular polarizer over each lens is a cheap hardware complement against glare
(identical filters on both stereo lenses).

### Recovery: three layers

1. **Driver crash:** the process is respawned by launch. `component_runner` creates the
   component in `main()`, so a respawn restores it completely. A generic component container
   comes back empty after a respawn, and reloading it from launch races with DDS still
   advertising the dead container's service. Tried here with a demo component: reloading
   from launch failed on the first respawn (and, with a delay added, on the second);
   `component_runner` came back 3 of 3 times in 2-5 s.
2. **Camera stops reporting** (crash, USB drop): the driver rebuilds its pipeline from its own
   diagnostics (`i_restart_on_diagnostics_error`). depthai's own reconnect is off
   (`DEPTHAI_RECONNECT_TIMEOUT=0`, D-027): after a crash the camera reboots anyway, and its 10 s
   of reconnect attempts only delayed the driver's restart.
3. **Driver alive but silent:** `camera_monitor` calls `/oak/stop_driver` and
   `/oak/start_driver` after 25 s of silence (10 s in simulation, where it is the only
   recovery), with backoff (10 s doubling to 120 s) so a dead camera cannot cause a restart
   storm. It was 10 s: on 2026-12-11 it fired in the middle of the driver's own restart, the
   two restarts collided ("MessageQueue was closed") and the picture was gone ~30 s per crash.

The multi-threaded executor matters: the driver blocks a callback while it waits for the
USB device, and with one thread its parameter and start/stop services would stop answering
exactly when the watchdog and `horizon_ae` need them.

## Changes to the architecture document

- Device table: OAK-D -> **OAK-D LR**; ROS 2 driver `depthai_ros_driver_v3` (run through
  `component_runner`); colour leaves the camera as H.265.
- Camera numbers: f = 1104 px at 1920 width (82 deg HFOV); A-0 buoy ~11 px at 20 m; stereo
  is the strong range cue to ~15 m.
- Processes: the camera driver (and later the camera-side perception) is its own process,
  the LiDAR pipeline another, so one sensor's fault cannot take down the other.
- Frame name: `oak_rgb_camera_optical_frame` (was `oak_rgb_optical_frame`).

## To confirm on the first hardware run

These could not be tested without the camera; the steps above check each one.

- ~~The aligned depth is 1280x800 via the decimation filter.~~ Measured 2026-11-28: that
  filter slows depth to ~4 fps through ROS (E-010); depth is now 1920x1200, 9.9 Hz, 234 ms.
- ~~Colour 1920x1200 at 30 fps undistorted + H.265 + stereo at 15 fps fit the camera.~~ Measured
  2026-11-28: colour 30 fps + H.265 fit; stereo fits at 10-12 fps, not 15 (see above).
- The exposure region is in sensor pixels: tilting the camera so the band covers sky or water
  should visibly change brightness.
- Whether this unit is the USB or the PoE variant (the probe prints the link).

## Measured on our unit (2026-11-28, bench, Jetson Orin Nano, JetPack 7.2.1)

Device `194430100191645A00`, OAK-D-LR, **USB** (link `SUPER_PLUS`; the PoE question Q-008 is
settled), bootloader 0.0.28 (a "network bootloader update" warning appears; it does not
apply to USB use, not flashed).

| Item | Value |
| --- | --- |
| Colour intrinsics (1920x1200) | fx 1142.5, fy 1142.7, cx 934.5, cy 592.0: HFOV **80.1 deg** (architecture assumed 1104 px / 82 deg) |
| Baselines | B-C 15.00 cm, A-B 9.96 cm, A-C 5.03 cm; stereo rotation 0.55 deg |
| Colour | 30.0 fps, 0 dropped, latency p50 42 ms / p95 48 ms, H.265 20.0 Mbit/s |
| Depth 1280x800 @ 15 fps | 15.0 fps, latency **391-454 ms** (saturated: rejected) |
| Depth 1280x800 @ 10 / 12 fps | 0 dropped, latency p50 155 / 157 ms |
| Depth 960x600 @ 15 fps | 0 dropped, latency p50 116 ms |
| Chip temperature | 42 C after 20 s indoors |
| Min stereo depth | 1.20 m |

Still to do on the bench: depth accuracy at 3 m and 8 m, ROS launch checks, unplug test.
