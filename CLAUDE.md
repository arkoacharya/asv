# CLAUDE.md: instructions for AI agents working in this repository

<!-- asv-agent-instructions v1 (apply_overlay.sh uses this marker) -->

You are working on the software of an autonomous surface vehicle for **RoboBoat 2027**
(ROS 2 Jazzy, Jetson Orin Nano, Pixhawk V6X with ArduPilot Rover, VN-200, UM982, OAK-D LR,
Livox Mid-360). Apon is the only software engineer; you write code with him.

## 1. Before you start

1. Read `PROJECT_MEMORY.md`: section 5 (status), your phase in section 6, the decisions and
   plan changes it cites (sections 7-8), section 10 (errors) and section 11 (pitfalls).
2. Read `docs/conventions.md` and the README of every package you will touch.
3. If the task changes a decision or the plan, say so before writing code, argue the
   alternatives, and record the outcome as a `D-` or `C-` entry.

## 2. How to work

- **Argue before deciding.** For every design choice: state the proposal, at least one real
  alternative, compare them on the criteria that matter (robustness first), then conclude.
  Put the comparison in the package README's "Design decisions" section.
- **Follow the driver pattern** (see `vn200_driver`, `oak_tools`): ROS-free core with unit
  tests, thin component, bench probe without ROS, simulator speaking the real protocol,
  bring-up steps each with an exit check, troubleshooting table.
- **Never overwrite** existing work you have not read. Never touch another package's files
  without saying why in the execution log.
- **Safety:** only `actuator_gate` writes `/mavros/rc/override`. New control code runs in
  shadow mode before it drives the boat.
- **Features (D-022):** every capability is registered in `src/asv_bringup/config/features.yaml`
  and built on `asv_system` `FeatureNode`; it runs only while a task holds a lease on it.
  Read `docs/architecture/FEATURES.md` before writing any node of a layer.
- **IDs are reserved by pushing** a stub entry to `main` before use; several chats share this
  repo (`docs/conventions.md` section 11, E-029).
- **Push or hand over before you finish.** Unpushed work in a sandbox is lost when the chat
  ends (E-029): push when Apon asks, otherwise leave a patch in the Project and say so.
- **Numbers about the boat** are tagged (`MEASURED / TEAM / SPEC / GUESS`); never present a
  GUESS as a measurement.
- Commit only when Apon asks. Commit subject starts with the task ID (`T-103: ...`). End agent
  commits with the attribution lines your harness gives you.

## 3. Build and test

On the Jetson or any Ubuntu 24.04 machine with ROS 2 Jazzy installed natively:

```bash
cd ~/asv
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose
python3 tools/check_repo.py
```

In a Claude cloud sandbox `packages.ros.org` and Docker Hub are blocked (E-001). Install ROS 2
Jazzy from RoboStack instead (~2 GB, ~10 min). The depthai driver is not in RoboStack:
OAK launch files run only with `sim:=true` there.

```bash
# micromamba from GitHub releases (allowed), then a conda env with ROS 2 Jazzy
mkdir -p ~/mamba && cd ~/mamba
curl -fsSL -o micromamba \
  https://github.com/mamba-org/micromamba-releases/releases/latest/download/micromamba-linux-64
chmod +x micromamba
export MAMBA_ROOT_PREFIX=~/mamba/root
./micromamba create -y -n ros -c conda-forge -c robostack-jazzy \
  ros-jazzy-ros-base ros-jazzy-ament-cmake-python ros-jazzy-ament-cmake-pytest \
  colcon-common-extensions catkin_pkg pytest python=3.12
./micromamba install -y -n ros -c conda-forge -c robostack-jazzy \
  ros-jazzy-diagnostic-updater ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-ros-py ros-jazzy-ffmpeg-image-transport-msgs eigen numpy py-opencv
eval "$(./micromamba shell hook -s bash)" && micromamba activate ros
export CC=/usr/bin/gcc CXX=/usr/bin/g++      # system compiler works with the env
export LDFLAGS="-L$CONDA_PREFIX/lib -Wl,-rpath,$CONDA_PREFIX/lib -Wl,-rpath-link,$CONDA_PREFIX/lib"  # E-005
cd /path/to/asv && colcon build && colcon test && colcon test-result --verbose
```

In the sandbox `ros2 topic hz/echo` often see nothing (E-011): set
`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and check topics with a small rclpy subscriber.

Hardware-only steps (probes, bring-up) cannot run in a sandbox: write them, test them against
the simulator, and add them to `PROJECT_MEMORY.md` section 13.

## 4. Before you finish

Update `PROJECT_MEMORY.md` as its section 1 says: `Last updated` line, status, task rows,
an execution-log entry at the top (what, how verified, what is left), errors, questions,
hardware checks, decisions and plan changes, repo map. Run `python3 tools/check_repo.py`.
In a claude.ai Project session, also write the file to the Project doc `claude/project-memory.md`.

## 5. Where things are

| Need | Look in |
| --- | --- |
| Plan, status, decisions, logs | `PROJECT_MEMORY.md` |
| Rules (layout, names, units, time, params, QoS, tests, git) | `docs/conventions.md` |
| Full design (snapshot; later changes in the memory file) | `docs/architecture/ARCHITECTURE.md` |
| What a package should do | its `README.md` |
| Sensor bring-up, topics, troubleshooting | `docs/sensors/` |
| Order of work from zero to first sensors | `docs/GETTING_STARTED.md` |
| Shared helpers (angles, geodesy, StreamCache, tagged values) | `src/asv_common` |
| Feature registry, how features activate | `src/asv_bringup/config/features.yaml`, `docs/architecture/FEATURES.md` |
| Index of all documentation | `docs/README.md` |
| Competition strategy (2027 tasks, finals) | `docs/strategy/README.md` |
| Control design evidence | `tools/studies/dp_station_keeping/` |
