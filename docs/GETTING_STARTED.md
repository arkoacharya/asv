# Getting started: from nothing to the first sensors on the bench

Written 2026-11-27 for the real starting point: no ROS installed, no repo on any machine, no
sensor connected. The code for the VN-200 and the OAK-D LR already exists and passes in
simulation (`PROJECT_MEMORY.md` section 5); these steps make it real on your machines, in an
order where each step proves the next one can work. **Do not skip an exit check.**

| Step | What | Where | Time |
| --- | --- | --- | --- |
| 1 | Repo on GitHub | laptop | 15 min |
| 2 | ROS 2 + build + simulator demo | laptop | 1 h |
| 3 | ROS 2 + build + simulator demo | Jetson | 1 h |
| 4 | VN-200 on the bench | Jetson | 1-2 h |
| 5 | OAK-D LR on the bench | Jetson | 2 h |
| 6 | Both sensors together, first recording | Jetson + laptop | 30 min |
| 7 | In parallel: hull numbers, ArduPilot, UM982 wiring | boat | ongoing |
| 8 | Next code: UM982 driver (T-103) | with Claude | — |

Why this order: software first, because every later step needs a working build and a known-
good simulator to compare against (if the real sensor misbehaves, you already know the code
works). The laptop before the Jetson, because it has a screen and RViz and is where you will
develop; the Jetson is where sensors plug in. The VN-200 before the OAK-D LR, because the
camera's horizon exposure and the combined launch use the VN-200's attitude, and its bench
test is simpler.

---

## 1. Put the repo on GitHub (laptop)

Use `asv_repo_2026-11-27.tar.gz`. It already contains the full history (VN-200 commit,
OAK-D LR commit, skeleton commit), so the older `asv_oak.tar.gz`, the `.patch` and the overlay
are no longer needed.

```bash
tar -xzf asv_repo_2026-11-27.tar.gz -C ~      # creates ~/asv
cd ~/asv && git log --oneline                  # 4 commits, newest: T-003 ...
```

Create an **empty** repository (done: `arkoacharya/asv`) on GitHub named `asv` (no README, no .gitignore), then:

```bash
git remote add origin git@github.com:<your-user>/asv.git
git push -u origin main
```

Then connect your GitHub account to Claude, so future sessions work on this repo directly
instead of on uploads (Q-011).

Exit: the repo page shows the files; the **Actions** tab shows the `ci` workflow running
(green expected; if red, send Claude the log).

## 2. Laptop: ROS 2 Jazzy, build, tests, simulator

The laptop must run **Ubuntu 24.04** (native or dual boot; a VM or WSL works for building
but makes USB devices and RViz painful).

```bash
cd ~/asv
./scripts/install_ros2_jazzy.sh desktop       # once; desktop = with RViz
source ~/.bashrc
sudo apt install -y ros-jazzy-ffmpeg-image-transport   # to view the camera's H.265 later
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose
python3 tools/check_repo.py
python3 src/asv_drivers/vn200_driver/test/sim_integration.py --probe build/vn200_driver/vn200_probe
python3 src/asv_drivers/oak_tools/test/sim_integration.py
ros2 launch asv_bringup sensors.launch.py sim:=true rviz:=true
```

Exit:
- `colcon test-result`: 0 errors, 0 failures (one skip is fine: the `depthai` Python module is
  only installed on the Jetson by `setup_oak_host.sh`).
- `check_repo: 22 packages, 0 errors`.
- Both `sim_integration.py` print `PASS` / `RESULT: PASS`.
- RViz: the hull box rocks on the grid; the colour panel shows red buoys left, green right;
  the horizon moves with the hull; two yellow lines (exposure band) follow the water.

## 3. Jetson: the same, without RViz

Check it runs Ubuntu 24.04 (`cat /etc/os-release` says `noble`); the install script refuses
anything else. Use the Jetson's highest power mode (`sudo nvpmodel -q` shows the current one).

```bash
git clone git@github.com:<your-user>/asv.git ~/asv && cd ~/asv
./scripts/install_ros2_jazzy.sh               # ros-base
source ~/.bashrc
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test && colcon test-result --verbose
python3 src/asv_drivers/vn200_driver/test/sim_integration.py --probe build/vn200_driver/vn200_probe
python3 src/asv_drivers/oak_tools/test/sim_integration.py
ros2 launch asv_bringup sensors.launch.py sim:=true
```

Watch it from the laptop: connect laptop and Jetson to the same network (an Ethernet cable is
the most reliable), make sure both use the same `ROS_DOMAIN_ID` (default 0) and Cyclone DDS (the
install script sets it), then on the laptop run `rviz2 -d ~/asv/src/asv_bringup/rviz/oak.rviz`
or `ros2 topic hz /vn200/imu`.

Exit: same as step 2, and from the laptop `ros2 topic list` shows `/vn200/imu` and `/oak/status`.

## 4. VN-200 on the bench (Jetson)

Follow `docs/sensors/vn200.md`, steps 1, 2 and 4 (step 3, mounting, waits for the boat):

```bash
sudo ./scripts/setup_vn200_host.sh            # then log out and back in
ros2 run vn200_driver vn200_probe --seconds 20
ros2 launch asv_bringup vn200.launch.py
```

Exit: probe `RESULT: PASS`; the sign checks in the doc's table (roll positive when the right
side goes down, pitch negative nose-up); `ros2 topic hz /vn200/imu` ~200;
`/vn200/status` gravity angle < 2 deg. Write down the answers to Q-007 (USB or UART, own
antenna or not).

## 5. OAK-D LR on the bench (Jetson)

Follow `docs/sensors/oak_d_lr.md`, steps 1, 2 and 4:

```bash
sudo ./scripts/setup_oak_host.sh              # expect "... at 5000 Mbit/s"
./scripts/oak_probe.sh --save /tmp/oak
./scripts/oak_probe.sh --target-distance 3.0
./scripts/oak_probe.sh --target-distance 8.0 --save /tmp/oak8
ros2 launch asv_bringup oak.launch.py
```

Exit: probe `RESULT: PASS`, `[PASS] target depth` at 3 m and 8 m, depth overlay sits on the
objects; topic rates ~30 / ~15; `/stereo/camera_info` 1280 x 800; the **unplug test** recovers
within ~20 s. Note USB or PoE (Q-008) and the four "to confirm on the first hardware run" items.

## 6. Both together, first recording

```bash
ros2 launch asv_bringup sensors.launch.py
ros2 bag record -s mcap --storage-preset-profile zstd_fast \
  /oak/rgb/image_raw/ffmpeg /oak/rgb/camera_info /oak/stereo/image_raw /oak/stereo/camera_info \
  /oak/status /vn200/imu /vn200/status /tf /tf_static -o ~/bags/bench_$(date +%F)
```

Tilt and rock the two sensors together on a board for 2 minutes. Exit: in RViz the horizon
band moves with the rocking; `ros2 bag info` shows every topic at its rate. Keep the bag: it is
the first replay fixture.

## 7. In parallel, on the boat side (no code needed)

These unblock the next phases and can happen while software continues:

- **Measure the hull** (mass, beam, length, thruster positions; Q-006) and each sensor's
  mounting into `src/asv_bringup/config/boat/extrinsics.yaml`; set `measured: true` (T-109).
- **Pixhawk link (T-105):** `docs/sensors/pixhawk.md` steps 0-7 (firmware, Ethernet to the
  Jetson, `pixhawk_probe`, MAVROS + `/pixhawk/status`). No thrusters involved.
- **Pixhawk:** flash ArduPilot Rover, `FRAME_CLASS=2`, `FRAME_TYPE=2` (OmniX), RC calibration,
  an `RCx_OPTION=46` switch (RC override enable). Motor direction tests only with thrusters in
  water (T200s must not run dry). These become the parameter baseline (T-201).
- **RC link:** confirm the receiver (ExpressLRS?) and how it reaches the Pixhawk (Q-014).
- **UM982:** two antennas fixed as far apart as the hull allows (measure the baseline), a
  serial cable to the Jetson, the PPS pin wired to a Jetson GPIO header pin (pick it with Claude
  in T-103 before soldering), and the second serial port to the Pixhawk's GPS port.
- **Questions to settle:** Q-001 (venue water), Q-005 (RTK allowed?), Q-009 (hardware upgrades).

## 8. Next code: the UM982 driver (T-103)

Start a new chat in the RoboBoat Project: "Work on T-103 (UM982 driver)". If GitHub is
connected, Claude works on the repo directly; otherwise upload a fresh tarball of `~/asv`
(`tar -czf asv.tar.gz -C ~ asv --exclude=asv/build --exclude=asv/install --exclude=asv/log`).
Bring: UM982 board model and firmware version (if known), how the antennas are mounted, and
whether PPS is wired yet.

## Working rhythm from here

- One task ID per branch (`feat/T-103-um982-driver`), merged to `main` when its exit criteria pass.
- After every hardware session, tell Claude what passed and what failed (paste probe output);
  it goes into `PROJECT_MEMORY.md` (execution log, errors, hardware checks).
- Every Claude session ends with `PROJECT_MEMORY.md` updated and mirrored to the Project.
