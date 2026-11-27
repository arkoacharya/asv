# RoboBoat ASV software stack

ROS 2 Jazzy workspace for the autonomous surface vehicle (Ubuntu 24.04, Jetson Orin).
The design is in the project document *ASV Software Architecture: Tasks 1, 2, 3, 5*.
Sensors are integrated one at a time; each comes with a driver, a no-hardware simulator,
tests, and a bring-up checklist in `docs/sensors/`.

| Sensor | Status | Doc |
| --- | --- | --- |
| VectorNav VN-200 | driver, attitude_tf, simulator, tests | [docs/sensors/vn200.md](docs/sensors/vn200.md) |
| UM982 GNSS | next | |
| Livox Mid-360 | | |
| OAK-D | | |
| Pixhawk V6X (MAVROS) | | |

## Layout

```
asv/
├── docs/sensors/            bring-up checklists and design decisions per sensor
├── scripts/                 host setup: ROS 2 install, udev rules
└── src/
    ├── asv_interfaces/      custom messages (InertialStatus so far)
    ├── asv_description/     URDF; sensor positions come from the extrinsics file
    ├── asv_bringup/         launch files, config/boat (per hull), udev rule templates, RViz
    └── asv_drivers/
        ├── vn200_driver/    VN-200 driver, vn200_probe bench tool, vn200_sim.py
        └── attitude_tf/     base_footprint -> base_link (roll, pitch)
```

## Build

```bash
./scripts/install_ros2_jazzy.sh          # once
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose
```

Try it with no hardware: `ros2 launch asv_bringup vn200.launch.py sim:=true rviz:=true`.
