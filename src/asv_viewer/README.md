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
`/frame.jpg?mode=...`, `/depth?u=&v=` (normalized coordinates, JSON), `/status` (JSON).

Parameters: `port`, `host` (`0.0.0.0`), `max_fps` (10), `stream_width` (960), `jpeg_quality`
(75), `depth_min_m` / `depth_max_m` (0.5 / 20), `max_age_s` (1.0).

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
colormap) and the HTTP server (page, JPEG, MJPEG multipart, JSON, bad requests, one render per
period).
