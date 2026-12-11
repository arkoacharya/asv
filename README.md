# RoboBoat ASV software stack

ROS 2 Jazzy workspace for the autonomous surface vehicle (Ubuntu 24.04, Jetson Orin).
The design is in the project document *ASV Software Architecture: Tasks 1, 2, 3, 5*.
Sensors are integrated one at a time; each comes with a driver, a no-hardware simulator,
tests, and a bring-up checklist in `docs/sensors/`.

Start here: **[`PROJECT_MEMORY.md`](PROJECT_MEMORY.md)** (plan, decisions, status, logs),
[`docs/conventions.md`](docs/conventions.md) (rules), [`CLAUDE.md`](CLAUDE.md) (AI agents),
[`docs/architecture/ARCHITECTURE.md`](docs/architecture/ARCHITECTURE.md) (design snapshot).

| Sensor | Status | Doc |
| --- | --- | --- |
| VectorNav VN-200 | driver, attitude_tf, simulator, tests | [docs/sensors/vn200.md](docs/sensors/vn200.md) |
| UM982 GNSS | next (skeleton: `um982_driver`) | [src/asv_drivers/um982_driver](src/asv_drivers/um982_driver/README.md) |
| Livox Mid-360 | | |
| Luxonis OAK-D LR | Luxonis driver (configured), oak_probe, camera_monitor, horizon_ae, fake_oak, tests | [docs/sensors/oak_d_lr.md](docs/sensors/oak_d_lr.md) |
| Pixhawk V6X (MAVROS) | | |

## Layout

```
asv/
├── PROJECT_MEMORY.md        plan, decisions, status, logs: read first, update last
├── CLAUDE.md                instructions for AI agents
├── docs/                    conventions, architecture snapshot, sensors/ bring-up docs
├── scripts/                 host setup: ROS 2 install, udev rules, probes
├── tools/                   check_repo.py, studies/ (DP station-keeping study)
├── docker/  .github/        CI image and workflow (the Jetson runs ROS natively)
├── firmware/ models/ data/  safety MCU, model and dataset manifests
└── src/
    ├── asv_interfaces/      custom messages (InertialStatus, CameraStatus, StreamStatus)
    ├── asv_description/     URDF; sensor positions come from the extrinsics file
    ├── asv_bringup/         launch files, config/boat (per hull), udev rule templates, RViz
    ├── asv_common/          shared helpers: angles, local tangent plane, StreamCache, tagged values
    ├── asv_drivers/
    │   ├── vn200_driver/    VN-200 driver, vn200_probe bench tool, vn200_sim.py
    │   ├── attitude_tf/     base_footprint -> base_link (roll, pitch)
    │   ├── oak_tools/       OAK-D LR: oak_probe, camera_monitor, horizon_ae, fake_oak
    │   ├── component_runner/  runs one component per process, respawn-safe
    │   ├── um982_driver/    (skeleton) UM982 GNSS + dual-antenna heading
    │   └── safety_mcu_bridge/ (skeleton) e-stop state, battery, mode light
    └── asv_localization, asv_perception, asv_world_model, asv_control, asv_guidance,
        asv_planning, asv_safety, asv_skills, asv_mission, asv_comms, asv_sim, asv_tools
        (skeletons: each README gives purpose, planned nodes, topics, exit criteria)
```

## Build

```bash
./scripts/install_ros2_jazzy.sh          # once
sudo ./scripts/setup_dds_host.sh         # once: DDS buffers for full-size camera frames (D-021)
sudo ./scripts/setup_ffmpeg_host.sh --fix  # once on JetPack 7.2: a full ffmpeg for video recording (E-026)
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose
python3 tools/check_repo.py
```

Try it with no hardware: `ros2 launch asv_bringup sensors.launch.py sim:=true rviz:=true`
(VN-200 simulator + simulated OAK-D LR whose horizon rocks with the simulated waves).
