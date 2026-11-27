# asv_perception

Camera detector, beacon classifier, camera ranging, LiDAR pipeline.

| Status | Phase | Tasks | Language | Process |
| --- | --- | --- | --- | --- |
| skeleton (builds, no code) | 5 | T-501..T-505 | C++ composable nodes | Perception (camera process; LiDAR process) |

Status ladder (docs/conventions.md): planned -> skeleton -> implemented -> sim-verified ->
bench-verified -> water-verified. Only bench-verified or better runs in the boat launch.

## Purpose

Finds buoys, beacons, docks and obstacles and gives each a position with covariance in the
body frame. Camera side and LiDAR side run in **separate processes** so one sensor's fault
cannot take down the other; inside each, images and clouds pass zero-copy.

## Planned nodes and modules

| Name | Kind | Job |
| --- | --- | --- |
| `detector_trt` | component | Decode H.265 (NVDEC); horizon-band tiling from live attitude; one YOLO TensorRT FP16 engine with batched tiles; NMS across tiles |
| `beacon_classifier` | component | Halo colour classifier; **abstains below ~8 px**; votes per track |
| `camera_ranging` | component | Range per detection from stereo median (strong to ~15 m on the LR), water-plane intersection (needs on-water pitch calibration) and known size, fused with covariance |
| `lidar_pipeline` | components | Mid-360 (mounted upside down, C-004): deskew with VN-200 rates, level with attitude, water and self removal, clustering, RANSAC lines with the see-through rule for docks |

## Interfaces (planned)

Subscribes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/oak/rgb/image_raw/ffmpeg, /oak/stereo/image_raw, camera_info` | see oak_tools doc |  |
| `/livox/lidar` | livox_ros_driver2 output |  |
| `/vn200/imu, /tf` |  | Deskew, levelling, horizon band |

Publishes:

| Topic | Type | Notes |
| --- | --- | --- |
| `/perception/detections` | vision_msgs/Detection2DArray | Image-space boxes, class scores |
| `/perception/camera_objects` | vision_msgs/Detection3DArray | Body frame, with covariance |
| `/perception/lidar/objects` | vision_msgs/Detection3DArray | Clusters, body frame |
| `/perception/lidar/obstacles` | sensor_msgs/PointCloud2 | For the collision guard |
| `/perception/lidar/lines` | asv_interfaces (TBD) | Dock and pier lines |

## Parameters and config
- Model files in `models/` (ONNX); TensorRT engines built on the Jetson, never committed.

## Exit criteria

- [ ] Replay: every gate found in ten recorded runs, no false gates (with the world model)
- [ ] Detector recall on raw vs. H.265 frames of the same scenes measured (E-003)
- [ ] Latency from exposure to detection logged and inside the budget set in Phase 5

## Notes
- Training data comes from Phase 3-4 water runs (`data/` manifests, `asv_tools` dataset export).

## Links

- Architecture: `docs/architecture/ARCHITECTURE.md`
- Plan, decisions and status: `PROJECT_MEMORY.md` (tasks T-501..T-505)
