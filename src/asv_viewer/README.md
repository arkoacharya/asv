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
  a label and what to record, press Record. The Jetson runs `ros2 bag record` (MCAP, zstd) and
  stops it with Ctrl-C (SIGINT) when the time is up, so the bag is closed and indexed. Stop ends
  it early. Bags go to `bag_dir` (`~/asv/data/bags/<date>_<time>_<label>/`, git-ignored); the
  panel shows elapsed time, size, free space, the result and the last bags. One recording at a
  time; the bag usually starts ~0.5 s after the button while the recorder subscribes.

  | Choice | Topics | Size |
  | --- | --- | --- |
  | Camera (H.265 colour) | `/oak/rgb/image_raw/ffmpeg`, `camera_info`, `/oak/status`, `/tf*`, `/diagnostics` | ~2.5 MB/s |
  | Camera + depth | + `/oak/stereo/image_raw`, its `camera_info` | ~2.5 MB/s + depth (~46 MB/s raw, less after zstd) |
  | Every topic | `--all`, except decoded images | depends on what runs |
- Top line: camera health from `/oak/status`; colour and depth rates and ages. A stream that
  stops shows **STALE** in red instead of a frozen picture.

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
`POST /record/stop`.

Parameters: `port`, `host` (`0.0.0.0`), `max_fps` (10), `stream_width` (960), `jpeg_quality`
(75), `depth_min_m` / `depth_max_m` (0.5 / 20), `max_age_s` (1.0), `record_enabled` (true),
`bag_dir` (`~/asv/data/bags`), `min_free_gb` (2.0: refuse to start below it, stop early below half).

## Cost

- No browser connected: one message copy per frame, no rendering.
- Each mode is rendered at most `max_fps` times a second and shared by every browser.
  960 px JPEG at quality 75 is ~60-120 kB: ~1 MB/s per browser at 10 fps.
- With H.265 colour, the decoder (`image_transport republish ffmpeg -> raw`) decodes
  1920x1200 @ 30 in software on the Jetson: roughly one CPU core. Fine on the bench and for
  operating; in competition the detector will publish its own annotated, reduced image and the
  viewer will show that instead, so nothing decodes the full stream twice.

## Design decisions

| | RViz2 on the laptop | Foxglove | **This viewer** |
| --- | --- | --- | --- |
| Shore machine needs | ROS 2 + DDS over Wi-Fi (D-016 says no) | App + account; converter for our H.265 packets | **a browser** |
| Wi-Fi load | full raw images | full stream | **small JPEGs, rate capped on the boat** |
| Depth under cursor, probe box | no | partly | **yes** |
| Grows with the stack | plugins | panels | **layers: detections, tracks, map, task, health** |

Recording: a ROS bag of the camera's own topics, not a video of the page. Alternatives: an
MP4/MJPEG of the viewer stream (small, but downscaled, overlays burnt in, no depth values, not
replayable through the stack) or the browser's own screen recorder (on the laptop, lost if
Wi-Fi drops). The bag keeps full-resolution H.265 colour and metric depth with their
timestamps, replays through every node, and feeds training data (T-501); it is recorded on the
Jetson, so a Wi-Fi drop does not interrupt it. Stopping with SIGINT (SIGKILL only if the
recorder ignores it for 15 s) is what leaves a readable, indexed MCAP file.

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
colormap), the recorder (timed stop closes the bag, early stop, stubborn child killed, failed
child reports its output, bad durations, full disk, HTTP start/status/stop) and the HTTP server (page, JPEG, MJPEG multipart, JSON, bad requests, one render per
period).
