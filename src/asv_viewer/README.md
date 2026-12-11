# asv_viewer

Live viewer for the operator, in any browser on the boat's network (laptop or phone): colour
image, depth overlay, depth under the cursor, the probe's centre-box reading, camera health.
Nothing to install on the viewing machine.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| implemented (tests; sim-verified) | 1+ (grows every phase) | T-110 | Python | its own process on the Jetson |

## Use

```bash
ros2 launch asv_bringup oak.launch.py viewer:=true        # camera + viewer
# or, with the camera already running:
ros2 run image_transport republish --ros-args -p in_transport:=ffmpeg -p out_transport:=raw \
  -r in:=/oak/rgb/image_raw -r out:=/oak/rgb/image_decoded &
ros2 run asv_viewer web_viewer
```

Open `http://<jetson-ip>:8080` (`hostname -I` on the Jetson prints the address; on the Jetson
itself `http://localhost:8080`).

- **Colour / Colour + depth / Depth** buttons switch the picture. Depth colours: red = near,
  blue = far (log scale 0.5-20 m), black = no depth.
- **Hover** shows the depth under the cursor (median of a 7 x 7 window, in metres) and its age;
  **click** pins a point and keeps reading it once a second.
- **Yellow box** = exactly the box `oak_probe --target-distance` measures; its reading is shown
  on the picture and under it. Use it to aim the depth test.
- **Record** (panel under the picture): set minutes and seconds (or 10 s / 30 s / 1 min / 5 min),
  a label and what to record, press Record; Stop ends it early. One recording at a time.
  - **MP4 video: colour feed, full resolution** (first choice). Every colour frame the viewer
    receives goes, unscaled and in order, to `ffmpeg` (H.264, CRF 18, exact colour conversion).
    The clock starts at the first frame. Files: `video_dir`
    (`~/asv/data/videos/<date>_<time>_<label>.mp4`, git-ignored) plus `<name>_frames.csv`
    (`frame,stamp_ns,t_s`: the ROS time of every frame). The panel shows REC time, frames,
    size, frames dropped if the encoder falls behind, free space; afterwards the result and
    **download MP4 / frames CSV** links. Made for `rgb:=raw` (H.265 mode works too, through the
    decoder, at the decoder's rate). ~180 MB per minute at 1920x1200x30.
  - **ROS bag**: the Jetson runs `ros2 bag record` (MCAP, zstd) and stops it with Ctrl-C
    (SIGINT) when the time is up, so the bag is closed and indexed. Bags go to `bag_dir`
    (`~/asv/data/bags/<date>_<time>_<label>/`); the bag usually starts ~0.5 s after the button.

  | Bag choice | Topics | Size |
  | --- | --- | --- |
  | Camera | colour as the camera runs (below), `camera_info`, `/oak/status`, `/tf*`, `/diagnostics` | ~2.5 MB/s H.265; ~200 MB/s raw |
  | Camera + depth | + `/oak/stereo/image_raw`, its `camera_info` | ~2.5 MB/s + depth (~46 MB/s raw, less after zstd) |
  | Every topic | `--all`, except decoded images and image_transport sub-topics | depends on what runs |

  Colour follows the viewer's mode: H.265 mode (viewer on `image_decoded`) records the camera's
  own `/oak/rgb/image_raw/ffmpeg`; raw mode and the simulator record `/oak/rgb/image_raw`.
  Never `/ffmpeg`, `/compressed`, ... in raw mode: the driver advertises them through
  image_transport and encodes each one on the Jetson's CPU as soon as anything subscribes.
- Top line: camera health from `/oak/status`; colour and depth rates and ages. A stream that
  stops shows **STALE** in red instead of a frozen picture.
- The Record panel also shows, before anyone presses Record, when this machine's ffmpeg cannot
  make the MP4 (tested at start with a 4-frame encode). JetPack 7.2's own ffmpeg
  (`8.0.1-nvidia1`) has no libx264 and no swscale (E-026): `sudo ./scripts/setup_ffmpeg_host.sh --fix`.
- A **yellow note** in the Record panel means this machine's ROS transport loses full-size raw
  frames (see "Raw frames need DDS buffers" below); the colour rate in the top line shows how
  many arrive. Fix once with `sudo ./scripts/setup_dds_host.sh`.

### Frames for labelling

```bash
mkdir frames && ffmpeg -i 2026-12-11_160355_bench.mp4 -fps_mode passthrough frames/%06d.png      # every frame
ffmpeg -i 2026-12-11_160355_bench.mp4 -vf "select=not(mod(n\,10))" -fps_mode passthrough frames/%06d.png  # every 10th
```

ffmpeg numbers files from 1; row `frame` in the CSV counts from 0 (file `000001.png` = row 0).
Consecutive frames at 30 fps are nearly identical: for a labelling set, every 5th-15th frame
is usually enough.

### Raw frames need DDS buffers

A 1920x1200 raw frame is 6.9 MB, sent as hundreds of UDP fragments with best-effort QoS: one
lost fragment loses the frame. Measured with a normal user, 30 Hz publisher, rclpy subscriber
(T-110, E-025):

| Middleware and setup | Frames received of 30/s |
| --- | --- |
| Fast DDS, defaults | 3-7 |
| Cyclone DDS (D-016), Ubuntu's 208 KB socket limit | 1.8 |
| Cyclone + `cyclonedds.xml`, limit still 208 KB | 0.5 |
| **Cyclone + `cyclonedds.xml` + 32 MB limit** (`setup_dds_host.sh`) | **30.1** |

With the setup, the viewer recorded 300 of 300 frames in 10 s at 1920x1200, 0 dropped, every
MP4 frame a consecutive camera frame (D-021).

## Interfaces

Subscribes (best-effort QoS, newest sample only, each in a StreamCache with 1 s max age):

| Topic | Type | Notes |
| --- | --- | --- |
| `colour_topic` (`/oak/rgb/image_decoded`; launch uses `/oak/rgb/image_raw` for `sim:=true` or `rgb:=raw`) | `sensor_msgs/Image` | bgr8, rgb8, bgra8, rgba8, mono8 |
| `depth_topic` (`/oak/stereo/image_raw`) | `sensor_msgs/Image` | 16UC1 mm or 32FC1 m, aligned to colour (any size) |
| `status_topic` (`/oak/status`) | `asv_interfaces/CameraStatus` | health line |

HTTP (port `port`, default 8080): `/` page, `/stream.mjpg?mode=colour|blend|depth`,
`/frame.jpg?mode=...`, `/depth?u=&v=` (normalized coordinates, JSON), `/status` (JSON),
`/record` (JSON), `POST /record/start` (`{"seconds": 60, "label": "x", "preset": "camera"}`),
`POST /record/stop`, `/video` (JSON: state, recent videos, `transport_warning`),
`POST /video/start` (`{"seconds": 60, "label": "x"}`), `POST /video/stop`, `/files/<name>`
(download a finished `.mp4` or `_frames.csv` from `video_dir`; bare names only).

Parameters: `port`, `host` (`0.0.0.0`), `max_fps` (10), `stream_width` (960), `jpeg_quality`
(75), `depth_min_m` / `depth_max_m` (0.5 / 20), `max_age_s` (1.0), `record_enabled` (true),
`bag_dir` (`~/asv/data/bags`), `min_free_gb` (2.0: refuse to start below it, stop early below
half), `video_dir` (`~/asv/data/videos`), `video_crf` (18: lower = larger, closer to the
original), `video_preset` (`ultrafast`: least CPU), `video_threads` (4), `video_exact_colour`
(true; false saves ~18% encode time but every colour comes back ~3-5 levels darker).

## Cost

- No browser connected: one message copy per frame, no rendering.
- Each mode is rendered at most `max_fps` times a second and shared by every browser.
  960 px JPEG at quality 75 is ~60-120 kB: ~1 MB/s per browser at 10 fps.
- With H.265 colour, the decoder (`image_transport republish ffmpeg -> raw`) decodes
  1920x1200 @ 30 in software on the Jetson: roughly one CPU core. Fine on the bench and for
  operating; in competition the detector will publish its own annotated, reduced image and the
  viewer will show that instead, so nothing decodes the full stream twice.
- MP4 recording, 1920x1200 at 30 fps: libx264 `ultrafast` with exact colour encoded 68 fps on
  2 sandbox cores (83 without exact colour), so about half of 2 cores while recording. The Orin
  Nano has no hardware video encoder; on its CPU the rate is not measured yet (section 13). If
  it cannot keep up, the panel counts dropped frames, never buffers them (queue of 8 frames).

## Design decisions

| | RViz2 on the laptop | Foxglove | **This viewer** |
| --- | --- | --- | --- |
| Shore machine needs | ROS 2 + DDS over Wi-Fi (D-016 says no) | App + account; converter for our H.265 packets | **a browser** |
| Wi-Fi load | full raw images | full stream | **small JPEGs, rate capped on the boat** |
| Depth under cursor, probe box | no | partly | **yes** |
| Grows with the stack | plugins | panels | **layers: detections, tracks, map, task, health** |

Bag recording (kept beside the MP4: bags replay through the stack): the camera's own topics,
not a video of the page. Alternatives: an MP4/MJPEG of the viewer stream (small, but downscaled, overlays burnt in, no depth values, not
replayable through the stack) or the browser's own screen recorder (on the laptop, lost if
Wi-Fi drops). The bag keeps full-resolution H.265 colour and metric depth with their
timestamps, replays through every node, and feeds training data (T-501); it is recorded on the
Jetson, so a Wi-Fi drop does not interrupt it. Stopping with SIGINT (SIGKILL only if the
recorder ignores it for 15 s) is what leaves a readable, indexed MCAP file.

MP4 of the colour feed (asked for 2026-12-11: "I just want the feed that I'm seeing to be
recorded as mp4", for labelling). Alternatives argued:

| | bag, converted to MP4 afterwards | console recorder (`asv_console`, T-112) | **live MP4 here** |
| --- | --- | --- | --- |
| What you get | MP4 after a second step | MP4; in raw mode the newest frame resampled to 1280 px / 15 fps | **MP4 at once: every received frame, full size** |
| Disk while recording, raw mode | ~200 MB/s (raw bag) | ~1 MB/s | **~3 MB/s** |
| Exact frames for labelling | yes, after export | no (resampled, scaled) | **yes, plus a timestamp per frame** |
| Crash or power cut | bag readable | file playable | **file playable (fragmented MP4 until the end)** |

Encoding: H.264 (`libx264`, CRF 18) because every player and labelling tool opens it and the
Orin Nano has no hardware encoder anyway; H.265 would halve the size at several times the CPU.
Lossless (FFV1, or PNG per frame) would be exact to the bit at ~10x the size and opens in fewer
tools. Measured on a deliberately hard pattern (sharp colour edges everywhere) PSNR is 29 dB;
flat colours come back exact. ffmpeg's default BGR->YUV conversion truncates (grey 100 came
back 96.3); `-sws_flags accurate_rnd+full_chroma_int` makes it exact for ~18% more CPU, and is
the default because colour is what a buoy detector learns from. Timestamps: the MP4 is encoded
at a nominal rate, then its timestamps are rescaled (no re-encoding) to the measured rate, so
players show real time; the CSV keeps each frame's ROS stamp.

Raw-frame transport (D-021): the viewer warns rather than fixes, because the fix is
machine-wide (OS socket limit, every ROS process's middleware). `setup_dds_host.sh` does it
once; `cyclonedds.xml` only *requests* 32 MB (`max`), never requires it (`min`): with `min`
above the OS limit Cyclone refuses to create participants and every node fails to start.

RViz stays the development tool (3D, TF). This viewer is the operating tool. Standard library
HTTP server: no web framework to install or break; MJPEG works in every browser without
JavaScript decoding.

## Planned layers

- Detections and their ranges (Phase 5), tracks and the semantic map (Phase 5).
- Localization health, mode, current task and time left (Phases 3, 7).
- LiDAR bird's-eye view (Phase 5).

## Tests

```bash
colcon test --packages-select asv_viewer && colcon test-result --verbose
```

Overlay maths (encodings, row padding, depth formats, window median, probe box, modes,
colormap), the bag recorder (timed stop closes the bag, early stop, stubborn child killed,
failed child reports its output, bad durations, full disk, HTTP start/status/stop), the MP4
recorder (needs `ffmpeg`/`ffprobe`: every frame for the set time with ffprobe's frame count =
frames = CSV rows, rate correction, early stop with an odd size, no-frames timeout, drops
counted when the encoder is behind, size change skipped, refusals, safe file serving, HTTP
record + download, exact colours and a guard that the fast path really is off), bag topics per
camera mode (no on-demand encoder topic in either mode, regex checked per topic), the transport
check (Fast DDS, small OS limit, missing config, other middleware) and the HTTP server (page,
JPEG, MJPEG multipart, JSON, bad requests, one render per period).
