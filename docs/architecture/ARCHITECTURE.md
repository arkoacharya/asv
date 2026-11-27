# ASV Software Architecture: Tasks 1, 2, 3, 5

> **Snapshot, not the live plan.** Exported on 2026-11-27 from the architecture document of
> 2026-10-13 (revision 22): <https://claude.ai/code/artifact/c3e9cd4c-beee-4148-a70a-d5ccae41f9ed>.
> Everything decided since then is in `PROJECT_MEMORY.md` (plan changes C-001...), which wins
> where the two disagree. Superseded here in particular:
>
> | Section below | Superseded by |
> | --- | --- |
> | OAK-D (plain) numbers, `oak_rgb_optical_frame` | C-009: OAK-D LR, f = 1104 px, stereo strong to ~15 m, frame `oak_rgb_camera_optical_frame` |
> | "Everything in one Docker image" | C-010: ROS natively on the Jetson; Docker for CI and laptops only |
> | Planning with MPPI | C-001 side-constrained passage planner for Tasks 1-2; C-003 MPPI deferred |
> | Wave-rejecting motion control, control law | C-008: cascade + accelerometer DOB + LF/WF wave filter presets, controller in `odom`, landmark-relative mode, heading-priority allocation, weathervaning off by default |
> | Livox mounting | C-004: Mid-360 mounted upside down |
> | Actuation / safety details | C-002: RC override switch (RCx_OPTION=46), latch after takeover, ELRS failsafe check |
> | UM982 use | C-005: heading only at NARROW_INT, baseline length check, PPS to chrony |
> | Perception and tracker | C-006: beacon classifier abstains below ~8 px, body-frame camera-LiDAR pre-association, IMM-EKF tracker |
> | Engineering practice | C-007: rx26 rules (ROS-free cores, StreamCache, declared params, param baseline, shadow mode, referees, replay fixtures, proven-only boat launch, tagged hull numbers) |
> | Repository tree | C-011 and `docs/conventions.md` |


Oct 13, 2026 · @apon

## Summary

The boat treats every task as a question asked of one persistent world map, answered by a small set of reusable motion skills, all running on top of a wave-rejecting position controller. Nothing is steered frame-by-frame from raw detections, and nothing depends on pre-surveyed course coordinates.

Three ideas carry the design:

- **See once, remember always.** Camera and LiDAR feed a tracker that keeps every buoy, beacon and dock as a persistent object with position, uncertainty and class probabilities. Task logic reads the map, so a missed frame never ends a task early.
- **Hold the water, not the wave.** The controller rejects slow pushes (wind, current, wave drift) aggressively through integral action and a disturbance observer, but filters out the fast back-and-forth of each wave instead of chasing it. That is the only way a 1 m boat holds position in heavy chop without thrashing its thrusters.
- **Geometry before learning.** Learning is used where it wins (detecting and classifying objects). Gate crossing, channel following, orbiting and docking are solved with explicit geometry on the map, which is testable, tunable and explainable to judges.

| Area | Decision |
| --- | --- |
| OS and middleware | Ubuntu 24.04 on the Orin Nano, ROS 2 Jazzy, everything in one Docker image |
| State estimation | `robot_localization` EKF: VN-200 inertial data + UM982 position and dual-antenna heading |
| Perception | YOLO on the OAK-D colour stream (TensorRT FP16 on the Orin GPU) + Mid-360 LiDAR clustering |
| Fusion | Each sensor reports independent measurements; fusion happens in the tracker, in the map frame |
| World model | EKF track per object, class probabilities, visibility-aware persistence, semantic layer for gates, channel and docks |
| Motion control | 3-DOF dynamic positioning: wave filter + disturbance observer + nonlinear PID with feedforward; line-of-sight guidance for paths |
| Actuation | ArduPilot Rover, OmniX frame; Jetson sends surge/sway/yaw commands as RC overrides with a timeout failsafe |
| Planning | Nav2 costmap + Smac planner + MPPI (omnidirectional model) for transits; task-specific primitives for precision moves |
| Mission executive | BehaviorTree.CPP v4 with Groot2; each skill is a ROS 2 action server |
| Safety | Hardware e-stops, RC-override timeout, independent LiDAR collision guard, geofence, supervisor with degraded modes |

## Platform baseline

Ubuntu 24.04 on the Orin Nano means JetPack 7.2.x, which brings CUDA 13.2 and TensorRT 10.16 to the Orin family and flashes the Orin Nano in Super mode by default ([NVIDIA JetPack 7.2.1 notes](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2.1.md)). That makes **ROS 2 Jazzy** the native distro, supported until May 2029, paired with Gazebo Harmonic for simulation. We still build one Docker image so the boat, laptops and CI run identical software.

Each device gets exactly one job it is best at, and every safety-relevant job has a second, independent source.

| Device | Link to Jetson | Rate | Primary job | Backup role | ROS 2 driver |
| --- | --- | --- | --- | --- | --- |
| VectorNav VN-200 | Serial, 921600 baud | 200 Hz IMU, 50 Hz INS | Angular rate, acceleration, roll and pitch | Its own GNSS fix cross-checks the UM982 | `vectornav` |
| UM982 + 2 antennas | Serial to Jetson, second serial to Pixhawk, PPS to GPIO | 10–20 Hz | Position (\~1 m) and dual-antenna heading | Feeds the Pixhawk's own estimator | Our `um982_driver` |
| Livox Mid-360 | Ethernet, PTP time sync | 10 Hz, \~200k points/s | Obstacle geometry, buoy and dock positions | Collision guard input | `livox_ros_driver2` |
| OAK-D | USB 3 | 30 Hz colour, 15–30 Hz depth | Colour images for detection, stereo range under \~12 m, H.265 log encoding | Stereo depth for the guard if LiDAR fails | `depthai-ros` |
| Pixhawk V6X (ArduPilot Rover, OmniX) | Ethernet, MAVLink | 50 Hz commands | Thruster mixing, RC manual control, RC-loss failsafe | Independent EKF to detect estimator faults | `mavros` |
| Jetson Orin Nano 8 GB | — | — | Estimation, perception, world model, planning, control, mission | — | — |

Two platform decisions follow from this table:

- **Never use the VN-200's yaw.** Its heading comes from a magnetometer or from motion, both unreliable on a slow boat with thruster currents. Roll and pitch from gravity are excellent, so we take attitude from the VN-200 and heading from the UM982.
- **Budget the 8 GB of shared memory.** CPU and GPU share it. Point clouds stay in the perception container (zero-copy), images are never duplicated across processes, and the detector runs one TensorRT engine with batched tiles rather than several models.

## State estimation and frames

The navigation state is estimated in metres in a local frame by two `robot_localization` EKFs, after we correct GNSS for antenna lever arm and timing ourselves. The 2026 handbook says teams may not know which course they are assigned until right before their slot (section 3.5), so nothing may depend on pre-surveyed coordinates; the map frame is anchored wherever the boat is switched on.

### Frame tree

| Frame | Parent | Published by | Meaning |
| --- | --- | --- | --- |
| `map` | — | — | Local east-north-up plane, origin = first good GNSS fix after boot (the datum) |
| `odom` | `map` | Map EKF | Smooth, continuous frame; never jumps |
| `base_footprint` | `odom` | Odom EKF | The boat on the water plane: x, y and yaw only |
| `base_link` | `base_footprint` | `attitude_tf` node, 200 Hz | Adds roll and pitch from the VN-200 |
| sensor frames | `base_link` | URDF, static | `vn200_link`, `gnss_main`, `gnss_aux`, `livox_frame`, `oak_rgb_optical_frame` |

Splitting `base_footprint` from `base_link` matters in heavy waves. The EKF estimates planar motion only, while the 200 Hz attitude transform rotates every LiDAR point and camera ray by the boat's true roll and pitch before anything is projected onto the water plane. Without it, a 5° pitch moves a buoy seen at 15 m by about 1.3 m.

### GNSS preprocessing (our `gnss_frontend` node)

1. **Timestamp at the measurement epoch.** The UM982 PPS disciplines the Jetson clock through chrony, and each fix is stamped with its GNSS epoch time, not its arrival time.
2. **Remove the lever arm.** The antenna sits high on the mast and swings with roll and pitch. We correct it with the VN-200 attitude: p\_ref = p\_antenna − R(roll, pitch, yaw) · r\_antenna. An antenna 0.8 m above the reference point moves 0.14 m sideways at 10° of roll, which would otherwise look like position noise at the wave frequency.
3. **Convert to the map frame** with a fixed local tangent plane from the datum (GeographicLib), carrying the receiver's own standard deviations as covariance.
4. **Convert heading** from true-north clockwise to ENU yaw, adding the antenna-baseline mounting offset.
5. **Pass Doppler velocity** through as a separate measurement. It is accurate to a few cm/s and never jumps.

We write this node rather than use `navsat_transform` because we need explicit control of lever arm, timing and heading conventions, and the node is small.

### Two EKFs

| EKF | Inputs | Output | Why |
| --- | --- | --- | --- |
| Odom EKF, 50 Hz | VN-200 yaw rate and acceleration, UM982 heading, UM982 Doppler velocity | `odom → base_footprint` | Continuous motion for control and perception; GNSS position jumps never enter it |
| Map EKF, 50 Hz | Same, plus UM982 position | `map → odom` | Ties the smooth frame to the world for maps and reports |

Both run in 2D mode, with `smooth_lagged_data` and a 1 s history so late GNSS fixes are inserted at their true time, and Mahalanobis rejection thresholds so a bad fix is discarded rather than followed.

### Health monitor

The `localization_monitor` node checks, at 5 Hz:

- normalized innovation squared of every GNSS update against its chi-square bound;
- UM982 position against the VN-200's independent GNSS fix;
- UM982 heading against integrated VN-200 yaw rate (short-term drift should be tiny);
- the Jetson EKF against the Pixhawk's own estimate, fed by the UM982's second port.

It publishes one health state (`OK`, `DEGRADED`, `LOST`) that the supervisor uses to pick a degraded mode.

## Perception and world model

Camera and LiDAR each produce independent measurements with honest uncertainty, and a multi-object tracker fuses them in the map frame into persistent objects. This is the component every task depends on, so it gets the most engineering.

### What must be seen, and how far

The hardest object is the Task 2 A-0 buoy: 20.3 cm wide and only 15 cm above water. With the OAK-D colour camera at 1280 px across a \~69° field of view (focal length ≈ 930 px), it spans about 9 px at 20 m and 19 px at 10 m.

| Object | Size | Camera range for class (approx.) | LiDAR role |
| --- | --- | --- | --- |
| Sur-Mark gate buoys (Task 1) | 39 in tall, 18 in wide | 30 m+ | Tall cluster, confirms gate pair |
| A-2 buoys, yellow mark (Task 3) | 1 ft tall, 36.8 cm | \~25 m | Precise position under \~20 m |
| A-0 buoys (Task 2) | 0.5 ft tall, 20.3 cm | \~12–15 m | Precise position under \~10 m |
| Light beacons | LED on a buoy | Colour at 15–25 m | Position of the host buoy |
| Dock cubes, slips | 16 in high, beige | Banner digits at \~15 m | Line fitting of piers and tines |
| Stationary vessels, patrol boat | \~1.1 m long | 20 m+ | Shape and velocity |

### Camera detector

- **Model:** an Ultralytics YOLO model (small or medium size) exported to a TensorRT FP16 engine and run on the Orin GPU. The OAK-D's onboard processor is too weak for the model size small buoys need, so the OAK-D only supplies colour frames, stereo depth and H.265 log encoding.
- **Horizon-band tiling.** Every buoy sits near the horizon. We compute the horizon line in each image from VN-200 roll and pitch, crop a full-resolution band around it, and run it as 2–3 batched tiles. Distant buoys get 2–3× more pixels than a whole-frame resize at similar compute. This is the single biggest range gain available without new hardware.
- **Classes:** `red_marker`, `green_marker` (Sur-Mark), `red_buoy`, `green_buoy`, `black_buoy`, `yellow_buoy`, `light_beacon`, `banner_1`, `banner_2`, `banner_3`, `vessel_yellow`, `vessel_black`, `dock`, `boat_other`. Three digits only, so a class per banner beats a separate OCR stage.
- **Data:** public RoboBoat imagery (MIT's team used the MHSeals dataset), RoboNation data sharing, and our own logged runs. Augment hard for glare and colour shift: MIT reported glare turning red buoys yellow and water reflections being detected ([MIT Arcturus TDR](https://robonation.org/app/uploads/sites/3/2026/02/TDR_MITArcturus_RB2026.pdf)). Evaluate on a held-out day and location.
- **Light beacon colour** gets its own small crop classifier that looks at the coloured halo, not the saturated white core, with voting across frames.

### Range for each camera detection

Three independent range cues are fused by inverse variance:

1. **Stereo:** median of valid depth pixels in the box (never the mean; invalid zeros bias it low). Good under \~12 m, poor beyond because error grows with distance squared.
2. **Water-plane geometry:** the ray through the bottom-centre pixel of the box (the waterline contact) intersected with the water plane, using the live 200 Hz attitude. Precise at short range, sensitive to pitch error at long range.
3. **Known size:** range ≈ focal length × true width / pixel width. Weak at long range (±1 px is ±7% at 20 m) but independent of attitude.

### LiDAR pipeline (C++, composable nodes, 10 Hz)

1. **Deskew** each scan with VN-200 angular rate; at 30°/s of yaw a 0.1 s scan otherwise smears.
2. **Level** points into `base_footprint` using full roll and pitch.
3. **Remove water and self:** drop points below the water plane plus 5 cm, points inside the hull box, and isolated spray.
4. **Cluster** on a 10 cm bird's-eye grid with connected components.
5. **Describe** each cluster: centroid, extent, height above water, point count, mean intensity.
6. **Fit lines** (RANSAC) on long, low clusters for dock piers and tines.

Mount the Mid-360 tilted forward 10–15°. Its field of view reaches only 7° below horizontal, so tilting moves the blind ring around the hull from \~6.5 m to about 2 m (for a 0.8 m mount height).

### Tracker

Options considered: global nearest-neighbour association, JPDA, and multi-hypothesis or random-finite-set filters. Course objects are sparse and mostly static, so **global nearest-neighbour with Mahalanobis gating** (solved with the Hungarian algorithm) is sufficient and debuggable.

Each track holds:

- **Kinematics:** an EKF on position and velocity with two motion models (stationary and constant velocity, mixed by an IMM), so buoys converge to a fixed point while the patrol boat keeps its velocity.
- **Class belief:** a categorical distribution updated from camera detections, weighted by confidence.
- **Attributes:** beacon colour, banner digit, LiDAR height and size.
- **Existence probability:** raised by detections, lowered only when the track lies inside a sensor's field of view and reliable range, is not occluded, and was still missed. Buoys behind the boat stay on the map.

Camera measurements arrive as bearing (precise) plus range (uncertain), giving an ellipse stretched along the viewing ray; LiDAR measurements are tight in both directions but carry no class. A track gets both over time, and if either sensor dies the other keeps it alive.

### Semantic layer

Built on top of tracks and republished at 5 Hz:

- **Gates:** a red and a green object of the same family, separated within the task's window (6–10 ft for Tasks 2 and 3). The handbook puts the red buoy on port, so a gate's polarity gives its direction of travel.
- **Channel:** gates chained into an ordered list with consistent direction.
- **Debris field:** black buoys and beacons beyond the last gate.
- **Marina:** piers, tines and slips from line fits, with banner digit, beacon colour and occupancy per slip.
- **Costmap layer:** inflated obstacles, red-beacon hazards with extra margin, channel walls, and the geofence.

## Wave-rejecting motion control

The boat holds its **mean** position and heading against wind, current and wave drift with a 50 Hz dynamic positioning (DP) controller, while deliberately riding the fast back-and-forth of each wave. This is the standard separation used in ship DP: feeding wave-frequency motion back to the thrusters only causes heavy control activity and wear ([Hassani et al.](https://paginas.fe.up.pt/%7Eapra/publications/CAMS10.pdf)). The same controller also tracks moving references, so station keeping and path following are one system.

> *Diagram "DP control loop" (10 blocks) is interactive in the live document; not reproduced here.*

The EKF keeps wave motion in (perception needs it); the observer strips it out and estimates the steady push b, so the controller only fights what it can win against.

### Why not fight every wave: the physics

These are approximate numbers for a \~30 kg, \~1 m boat with four T200s in OmniX at 16 V (each roughly 51 N forward, 40 N reverse):

| Quantity | Estimate | Consequence |
| --- | --- | --- |
| Thrust available per axis | \~145 N surge forward, \~115 N surge reverse, \~130 N sway | Large margin against slow pushes |
| Slow disturbance: 8 m/s wind side-on + 0.3 m/s current + wave drift | \~25 N total | About 20% of capacity: we can fight it hard |
| Wave-frequency push: 30 cm chop, 1.5 s period | \~120–150 N, reversing every 0.75 s | Needs all thrust, all the time |
| Delay through RC link, ESC and propeller spin-up | \~0.1–0.2 s | 25–50° of phase lag at the wave frequency, so cancellation turns into amplification |

So the realistic target is: **hold the mean position within \~0.2–0.3 m and heading within \~3°**, while the hull still moves ±0.1–0.15 m with each wave around that mean. For docking only, a low-gain wave-attenuation term can be switched on and tested (default off).

### Boat model

The controller and observer use the standard 3-DOF manoeuvring model (surge, sway, yaw), with parameters identified from our own tests:

```latex
\mathbf{M}\dot{\boldsymbol{\nu}} + \mathbf{D}(\boldsymbol{\nu})\boldsymbol{\nu} = \boldsymbol{\tau} + \mathbf{R}(\psi)^{\top}\mathbf{b}, \qquad \dot{\boldsymbol{\eta}} = \mathbf{R}(\psi)\boldsymbol{\nu}
```

Here η = (x, y, ψ) is position and heading in the map frame, ν = (u, v, r) is body velocity, M is mass plus added mass, D is linear plus quadratic drag, τ is thrust, and b is the slowly varying environmental force expressed in the map frame.

### DP observer: wave filter and disturbance estimator in one

The navigation EKF reports the true instantaneous pose, waves included, because perception needs it. The `dp_observer` node takes that pose and the commanded thrust and splits motion into a low-frequency part and a wave-frequency part, while estimating b:

```latex
\begin{aligned}
\dot{\boldsymbol{\xi}} &= \mathbf{A}_w(\omega_0)\,\boldsymbol{\xi} + \mathbf{E}_w\mathbf{w}_w, &\quad \mathbf{A}_w &= \begin{bmatrix}\mathbf{0} & \mathbf{I}\\ -\omega_0^2\mathbf{I} & -2\zeta\omega_0\mathbf{I}\end{bmatrix}\\
\dot{\boldsymbol{\eta}}_{LF} &= \mathbf{R}(\psi)\,\boldsymbol{\nu}_{LF}\\
\mathbf{M}\dot{\boldsymbol{\nu}}_{LF} &= -\mathbf{D}\boldsymbol{\nu}_{LF} + \boldsymbol{\tau} + \mathbf{R}(\psi)^{\top}\mathbf{b}\\
\dot{\mathbf{b}} &= -\mathbf{T}_b^{-1}\mathbf{b} + \mathbf{w}_b\\
\mathbf{y} &= \boldsymbol{\eta}_{LF} + \mathbf{C}_w\boldsymbol{\xi} + \mathbf{v}
\end{aligned}
```

It is a Kalman filter with three outputs that matter: the low-frequency pose and velocity the controller acts on, and b̂, the estimated push from wind, current and wave drift. The wave peak frequency ω0 changes with conditions, so a `wave_estimator` node finds it every few seconds as the peak of the spectrum of VN-200 horizontal acceleration over a 30–60 s window. A bank of filters tuned to different ω0 and blended by likelihood (the method of Hassani et al.) is the fallback if the spectral peak proves unstable.

Wind-chop periods of about 1–2.5 s put ω0 at 2.5–6 rad/s, while the controller works at 0.5–0.8 rad/s. That 3–12× separation is what lets the filter remove waves without slowing the controller down.

### Control law

```latex
\boldsymbol{\tau} = \underbrace{\mathbf{M}\dot{\boldsymbol{\nu}}_d + \mathbf{D}(\boldsymbol{\nu}_d)\boldsymbol{\nu}_d}_{\text{feedforward}} \; \underbrace{-\,\mathbf{R}(\psi)^{\top}\hat{\mathbf{b}}}_{\text{cancel disturbance}} \; \underbrace{-\,\mathbf{K}_p\mathbf{R}(\psi)^{\top}\operatorname{sat}(\tilde{\boldsymbol{\eta}}) - \mathbf{K}_d\tilde{\boldsymbol{\nu}} - \mathbf{K}_i\mathbf{R}(\psi)^{\top}\!\int\tilde{\boldsymbol{\eta}}\,dt}_{\text{feedback}}
```

with η̃ = η̂\_LF − η\_d (heading error wrapped to ±180°) and ν̃ = ν̂\_LF − ν\_d. In words:

- **Feedforward** produces the thrust a manoeuvre needs before any error appears.
- **Disturbance cancellation** pushes back against b̂ directly. This is what makes the boat lean into a steady wind instead of first drifting and then correcting.
- **Feedback** removes what the model and b̂ get wrong. The integral is small, frozen while thrust is saturated, and slowly leaking. A field study of a station-keeping USV abandoned plain PID because of sway-axis windup, and used scaled-down integration during saturation as anti-windup ([USV station-keeping field study](https://arxiv.org/pdf/1702.04941)).
- **Error saturation** caps the position error the feedback sees (\~1.5 m), so a far setpoint never commands a violent dash; large moves are the guidance layer's job.

Gains come from the identified model by pole placement on each axis, so retuning after a hardware change is a calculation, not guesswork: Kp = M ωn², Kd = 2ζωn M − D, Ki ≈ Kp ωn / 10, with ωn = 0.5–0.8 rad/s and ζ = 0.8–1.0.

### Heading choice: point into the weather when allowed

When a task does not constrain heading (waiting, slow transit, holding before the dock), a supervisor sets desired heading toward the direction of b̂, low-pass filtered with a deadband. Bow-on, the boat shows its smallest area to wind and waves, and OmniX surge uses all four thrusters in their stronger forward direction. When a task needs heading (camera on a banner, bow into a slip), the task wins.

### Path following with the same controller

Guidance never hands the controller a distant waypoint. It hands it a **reference point moving along the path** with position, velocity and acceleration (η\_d, ν\_d, ν̇\_d). MIT's 2026 team found that this moving setpoint fixed the stop-start, corner-cutting behaviour of waypoint-by-waypoint following ([MIT Arcturus TDR](https://robonation.org/app/uploads/sites/3/2026/02/TDR_MITArcturus_RB2026.pdf)).

The reference only advances while the boat is within an along-track tolerance of it, so if a gust pushes the boat back, the reference waits instead of running away. Cross-track error is handled by the same position loop and integral. Station keeping is simply a reference that does not move.

### Thrust allocation and output

ArduPilot Rover supports sideways motion on omni frames only in MANUAL mode ([ArduPilot forum](https://discuss.ardupilot.org/t/setup-and-horizontal-movement-of-the-omni-vehicle-rover-4-1-3/81002)), which matches our design: the Pixhawk sits in MANUAL, and the Jetson sends surge, sway and yaw as RC overrides through MAVROS at 50 Hz.

1. **Thrust maps:** the identified per-axis thrust curves (with forward/reverse asymmetry) convert τ in newtons to normalized commands u in \[−1, 1\].
2. **Saturation polytope:** in an X layout each thruster command is ±u\_surge ± u\_sway ± u\_yaw, so we enforce |u\_surge| + |u\_sway| + |u\_yaw| ≤ 1. Inside that limit no thruster ever clips. When the demand exceeds it, heading keeps priority and the translation vector is scaled down as a whole, keeping its direction.
3. **Slew limits** on each command protect the ESCs and reduce propeller ventilation.
4. **Timeout:** the RC override timeout (about 0.5 s) returns control to the RC transmitter if the Jetson stops sending. A transmitter switch selects pilot or Jetson control.

If thrust-stand data later shows ArduPilot's linear mixer is too imprecise, an `allocator` plugin computing per-motor commands on the Jetson replaces step 2 without touching anything above it.

### Alternatives considered

| Approach | Strength | Weakness | Verdict |
| --- | --- | --- | --- |
| PID on raw position | Simple | Chases every wave; sway windup in the field | Rejected |
| PID + wave filter + disturbance observer | Separates waves from drift, explicit disturbance estimate, cheap at 50 Hz, tuned from physics | Needs an identified model (one afternoon of tests) | **Chosen** |
| Sliding-mode control | Robust to model error | Chatter wears thrusters in waves; in a field comparison it gave the best heading but worse position | Rejected for the inner loop |
| Nonlinear MPC (acados) | Handles thrust limits, previews the path | Model-dependent and costly; a recent ASV study found solver time limited reactivity ([ASV station-keeping MPC study](https://arxiv.org/pdf/2310.07892)) | Upgrade path behind the same interface |
| Learned control (NN-MPC, RL) | Learns unmodelled effects | Needs data; large sim-to-real gap in waves | Later, trained on our logs |

### Identification and tuning

1. **Bollard tests:** tie the boat to a luggage scale and record pull per command level, per axis, both directions. Gives thrust maps and capacity.
2. **Coast-down tests:** run at speed, cut thrust, log the decay. Fits linear and quadratic drag per axis.
3. **Step tests** in calm water give mass plus added mass and yaw inertia; a least-squares script in `asv_tools` fits M and D from the logs.
4. **Pole placement** gives initial gains; then tune on water in calm, then chop.
5. **Targets:** low-frequency position error under 0.3 m RMS, heading under 3° RMS, path cross-track error under 0.3 m RMS.

Propeller ventilation (front thrusters breaching in steep chop) shows up as a sudden jump in b̂ that does not match wind. The supervisor logs it and limits commanded acceleration while it lasts.

## Task 1: Evacuation Route (entry and exit gates)

The boat finds both gates in the map, plans one smooth line through their midpoints along each gate's normal, and declares a gate passed only when the whole hull has geometrically crossed the gate segment. Task 1 must come first in every scored run and is required to qualify, so it is built for reliability, not speed.

**Rules that shape the design:** two pairs of tall Sur-Mark buoys (39 in above water, 18 in wide), red on port and green on starboard; the boat starts at least 6 ft before the first gate; it reports the time and position of finishing the entry gates and, at the end of the run, the exit gates.

### Approaches compared

| Approach | Used by | Failure mode |
| --- | --- | --- |
| Steer to the midpoint of whatever gate is in view; finished when no buoys are visible | Barunastra 2026 | One missed detection looks like "task complete" |
| Pre-surveyed GPS waypoints | Team Inspiration 2025 | Courses are assigned right before the run; layout changes break it |
| **Gate geometry from the persistent map, crossing tested in the map** | This design | Needs a working tracker, which every other task needs anyway |

### Algorithm

1. **Detect gates.** The semantic layer pairs a `red_marker` track with a `green_marker` track when their separation is within the configured window (default 1.5–6 m) and LiDAR height matches a tall marker. Each candidate is scored by distance from the boat and alignment with the boat's heading.
2. **Compute gate geometry.** For red position r and green position g: midpoint m = (r + g)/2, gate axis t = (g − r)/‖g − r‖, and travel normal n = t rotated +90°. Because the handbook puts red on port, this n always points the inbound direction, so the boat knows which way to go even if it starts at an angle.
3. **Plan.** A path from an approach point m1 − 3 n1, through m1 and m2, to an exit point m2 + 3 n2. If the two gates are not collinear, a cubic Hermite spline with tangents n1 and n2 joins them smoothly. Speed \~1 m/s.
4. **Follow** with the moving-reference path follower from the control section. The tracker keeps refining buoy positions as the boat closes in, and the path is re-solved whenever a gate estimate moves more than 0.2 m.
5. **Declare passage geometrically.** For each gate, the signed distance s = (p − m) · n of the boat's stern point must change from negative to positive while the boat's lateral offset (p − m) · t stays inside the gate's half-width minus half the beam. Gate 2 passed = entry complete; its time and position go to the reporter.
6. **Remember.** Both gates stay in the semantic map with their normals for the exit at the end of the run.

### Exit gates at the end of the run

The stored gates are traversed in reverse: plan to the inner point m2 + 3 n2, then follow the same line with direction −n through gate 2 and gate 1. On the way out, red is on starboard, which the stored geometry already accounts for. Live detections keep correcting the gate positions as the boat approaches.

### Failure handling

| Situation | Response |
| --- | --- |
| Only gate 1 visible at start | Plan through gate 1 and extend 5 m along n1; gate 2 appears and the path is replanned |
| Only one buoy of a gate seen | Hold position and yaw ±30° to scan; if still single after 10 s, use the known pair spacing from the other gate as a prior |
| Two candidate pairs (wrong pairing) | Reject pairs whose normal disagrees with the start heading by more than 60° or whose spacing is outside the window |
| Gate estimate jumps by more than 0.5 m | Slow to 0.3 m/s until the track settles |
| Hull too close to a buoy | Collision guard clips lateral motion; path is re-centred |

## Task 2: Debris Clearance (channel and debris field)

The boat chains gates into a channel inside walls it builds from the buoys, surveys the debris field by circling it with the camera facing inward, orbits each green beacon with a measured 360° turn, then retraces the stored channel home. This is the task where the persistent map pays off most: everything seen on the way in is reused on the way out and in the report.

**Rules that shape the design:** gates of small A-0 buoys (20.3 cm, 15 cm above water) 6–10 ft apart, red on port; black A-0 debris; light beacons where red = hazard to avoid and report, green = survivor to circle and report. Advanced points need correct interaction with the beacons; disruptive points need the lat/lon of every buoy in the debris field.

### Phase A: channel transit

1. **Next gate.** From the gates not yet passed, choose the one minimizing distance from the last gate plus a penalty on the angle between its normal and the last gate's normal. Reject candidates more than 60° off or farther than 12 m (configurable).
2. **Channel walls.** Polylines through consecutive red buoys (port wall) and green buoys (starboard wall) are written into the costmap as lethal lines, so no planner can cut out of the channel. Black buoys inside the channel are ordinary obstacles; passing between a black buoy and a coloured buoy emerges from the costmap without special code.
3. **Path.** A spline through gate midpoints with tangents along the gate normals, extended only up to the farthest confirmed gate.
4. **Speed limited by what has been seen:** the boat never plans past the farthest confirmed gate, and speed is capped so it can stop within the remaining confirmed path. At 1.5 m/s with 0.5 s reaction and 1 m/s² braking, stopping takes about 1.9 m.
5. **End of channel** requires all three: the last chained gate is passed; no gate candidate exists within 12 m in a ±60° cone after a scan (the boat holds position and yaws ±40°, which OmniX does without drifting); and debris objects are visible ahead. The exit point (last midpoint + 2 m along its normal) is stored.

### Phase B: survey the debris field

The goal is to see every object at least once from within reliable classification range (\~10 m for A-0 buoys).

- **Field region:** the convex hull of debris tracks, buffered by 4 m and clipped by the geofence. It grows as new objects appear.
- **Default sweep: circle the field, looking in.** OmniX lets the boat translate along the field's perimeter (\~5 m outside the hull) while keeping the camera pointed at the field's centroid. On a small field, one loop sees everything from several angles, which also resolves occlusions and firms up beacon colours.
- **Gap filling:** a coverage grid records which cells have been inside the camera's reliable range and field of view. If gaps remain after the loop, a greedy next-best-view step picks the reachable viewpoint with the most unseen area per metre travelled.
- **Stop** at 90% coverage, when two viewpoints in a row add nothing, or when the phase's time budget runs out.

Red beacons get an extra 1.5 m of inflation in the costmap the moment their colour is confirmed.

### Phase C: rescue (orbit) each green beacon

The orbit radius is chosen from the map, not fixed:

- Let d be the distance from the beacon to its nearest other obstacle, and c the required clearance (half the boat's diagonal plus 0.4 m, about 1 m). A circle of radius r passes that obstacle at distance |d − r|, so the boat needs r ≤ d − c.
- Choose r = min(3 m, d − c), and require r ≥ 1.2 m. If no such r exists, plan the smallest convex loop that encloses the beacon and its nearest neighbours instead.
- The `orbit` primitive moves the reference around the circle at constant speed, with the bow (and camera) facing the beacon throughout, again an OmniX advantage. Direction is whichever side has more free water.
- **Completion is measured, not timed:** the unwrapped angle of the boat's low-frequency position around the beacon must reach 360° plus a small margin.

Several green beacons are visited in nearest-first order.

### Phase D: return through the channel

Plan to the stored exit point, then follow the stored gate chain in reverse (normals flipped). Perception stays live, so any correction to buoy positions is applied on the way back.

### Reporting

After the survey, the reporter sends every debris-field track (black buoys and beacons with colour) converted to lat/lon through the map datum, and updates the list if the return trip refines positions.

### Failure handling

| Situation | Response |
| --- | --- |
| Next gate not yet visible | Hold at the last gate's exit point and scan; then creep 2 m along the last normal and scan again |
| A gate has one buoy missing | Infer the missing buoy from the channel width seen at neighbouring gates; mark it low-confidence |
| Beacon colour uncertain | Approach to 6–8 m with the camera on it; the colour classifier votes over at least 10 frames |
| Orbit blocked by drift or the patrol boat | Pause the reference, let the collision guard hold, resume the angle count when clear |
| Phase time budget exceeded | Skip remaining survey or orbits and return; report what is known |

## Task 3: Emergency Response Sprint (speed run)

The boat flies a pre-computed "teardrop": straight out along one tangent to a circle around the beacon, around the circle in the direction the beacon's colour demands, and straight back along the other tangent through the gate. The turn radius is chosen so the boat never has to slow down in the turn, which is what makes the loop time-optimal rather than merely correct.

**Rules that shape the design:** a gate of A-2 buoys (36.8 cm, 1 ft above water) 6–10 ft apart; a yellow mark buoy carrying the light beacon 40–100 ft (12–30 m) beyond; black obstacle buoys and stationary vessels may be nearby. Red beacon = circle counter-clockwise (beacon on port); green = clockwise (beacon on starboard). Score depends on time; the boat reports beacon colour and time.

### Approaches compared

| Approach | Used by | Weakness |
| --- | --- | --- |
| Convex hull of all visible buoys, followed around | Cornell 2026 ([TDR](https://robonation.org/app/uploads/sites/3/2026/02/TDR_CornellAutoBoat_RB26.pdf)) | Path shape depends on unrelated buoys; not time-optimal |
| PID holding a constant distance from the buoy | MIT 2026 | No preview: the boat cannot plan its speed for the turn |
| **Explicit teardrop with turn radius from speed limits** | This design | Needs the beacon position before committing, handled below |

### Geometry

Put the gate midpoint G at the origin, the beacon B at distance L, and a circle of radius r around B. Each tangent from G to the circle has length √(L² − r²) and leaves the G–B line at angle α = arcsin(r/L). The loop wraps the circle through π + 2α, so its length is:

```latex
S(r) = 2\sqrt{L^2 - r^2} + r\,(\pi + 2\arcsin(r/L))
```

For a counter-clockwise loop (red), the boat leaves on the right-hand tangent so the beacon passes on its left, and returns on the left-hand tangent; clockwise (green) is the mirror image.

### Choosing the turn radius

A boat with top speed v\_max and usable lateral acceleration a\_lat can hold full speed through a turn only if r ≥ v\_max² / a\_lat. A smaller radius shortens the path but forces braking; a larger one adds distance at no gain in speed. So:

- r\* = v\_max² / a\_lat, clamped between a clearance minimum (half-beam plus 0.8 m from the buoy) and 4 m.
- v\_max and a\_lat are measured, not guessed: full-throttle runs and constant-radius turns at increasing speed during tuning.
- The heading follows the velocity vector through the loop (lowest drag), not the beacon.

As an illustration only, with v\_max = 2.2 m/s and a\_lat = 1.5 m/s², r\* ≈ 3.2 m; at L = 20 m the loop is about 50 m, about 23 s plus acceleration.

### Speed profile

The reference accelerates at the measured limit to v\_max on the outbound tangent, holds speed through the arc (r = r\*), and stays at v\_max on the return until a braking point computed so the boat crosses the gate fast but stops before anything beyond it. Disturbance cancellation keeps the loop round in wind; the moving reference keeps it on time.

### Finding the beacon and committing to a direction

1. **Before the start:** while holding position behind the gate, the boat looks down the gate's normal. The yellow buoy is expected 12–30 m out, inside the horizon band the detector tiles at full resolution, and LiDAR clusters of its size are visible at \~20 m.
2. **If it is not yet seen:** cross the gate and run straight along the normal at moderate speed until it appears; MIT also found the yellow buoy hard to see from far away.
3. **Commit late, cheaply.** Because α is small (about 9° at L = 20 m, r = 3.2 m), both candidate tangents start almost straight at the beacon. The boat drives toward B and only commits to a side at about 2r + 3 m from it, once the colour has at least 10 consistent votes. Delaying the decision costs a fraction of a second.
4. **If the colour is still unknown** at the commit point, circle on the side with more free water to secure core points, and report the colour as unknown rather than guess.

### Timing and reporting

The run clock starts when the boat's bow crosses the gate line outbound and stops when its stern crosses inbound; both events come from the same geometric gate test as Task 1. The reporter sends the beacon colour and this time.

### Obstacles on the loop

Before committing, the planned loop is checked against the costmap. If a black buoy or stationary vessel violates clearance, the radius grows or the outbound tangent shifts outward; MPPI and the collision guard handle anything that appears later, including the patrol boat.

## Task 5: Navigate the Marina (docking)

The boat builds a geometric model of both piers from LiDAR, scans every slip head-on by sliding sideways down the marina, picks the lowest-numbered green slip, and drives in using its position **relative to the slip**, measured by LiDAR, rather than GNSS. GNSS is accurate to about 1 m and a slip leaves only tens of centimetres either side of the hull, so slip-relative control is not optional.

**Rules that shape the design:** two piers (N and S) of 20 in floating cubes, 16 in high, three slips each, slips about 60 in wide with 4–7 ft tines; a 24 in black number banner (1–3) per slip; red or green light beacons; some slips hold stationary vessels. A slip never has both a vessel and a green light, but a red slip may be empty. Core: any unoccupied slip; advanced: a green slip; disruptive: the lowest-numbered green slip. The boat reports pier (N or S) and slip number.

### Phase A: find the marina and model it

1. **Detect:** long, low LiDAR clusters (about 0.4 m above water) plus `dock` detections mark the marina.
2. **Fit:** RANSAC lines give each pier's backbone and the tines perpendicular to it. Consecutive tines bound a slip; each slip is a polygon with a **slip frame**: origin at the centre of its mouth, x pointing into the slip, y to the side.
3. **Track:** pier and slip geometry live in the semantic map and are refined with every scan.

### Phase B: scan the slips head-on

Banners and beacons face into the space between the piers, so seen from the marina entrance they are at grazing angles. Instead, the boat uses OmniX the way the 2026 champion did: it **slides sideways** along the space between the piers at \~0.3 m/s, heading turned to face one pier, then rotates 180° and slides back facing the other. Every slip is seen square-on from 1.5–2 m, where the banner fills the frame and the beacon colour is unambiguous.

For each slip, a small Bayesian record accumulates:

| Evidence | Source | Belief updated |
| --- | --- | --- |
| Beacon colour votes | Beacon classifier, associated to the slip polygon | P(green), P(red) |
| Points above water inside the polygon; `vessel_*` detections | LiDAR, camera | P(occupied) |
| Banner class votes | `banner_1/2/3` detections | Slip number |

The rule "never vessel and green" is applied as a consistency check: a slip that looks both occupied and green gets re-scanned.

### Phase C: choose the slip

In order of preference, each step only if the previous finds nothing:

1. Green, not occupied, lowest number (disruptive).
2. Any green, not occupied (advanced).
3. Not occupied and not red (core).
4. Not occupied (core, last resort).

Ties between piers go to the slip nearer the boat. Whether "lowest number" compares across both piers is an open question for the organisers.

### Phase D: enter, hold, leave

1. **Pre-dock pose:** on the slip's centreline, 1.5 m outside the mouth (adjusted to the space available), bow facing into the slip. The DP controller holds it until the boat is settled: error under 0.15 m and 5° for 2 s.
2. **Switch to the slip frame.** A `slip_relative_estimator` fuses LiDAR tine lines at 10 Hz with IMU and odometry propagation in between. It measures lateral offset as half the difference between left and right tine distances, heading error as the angle to the tine direction, and depth as the distance to the backbone. None of these depend on GNSS.
3. **Enter:** the reference moves along the slip centreline at 0.2 m/s, with the DP controller acting on slip-frame errors and the low-gain wave-attenuation term switched on.
4. **Docked:** the hull is fully inside the slip (stern past the tine ends by 0.2 m) or the bow is 0.3 m from the backbone. Hold for 5 s; the reporter sends pier and slip number.
5. **Leave:** reverse along the centreline to the pre-dock pose. LiDAR covers the stern, so reversing is as safe as going forward.

### Failure handling

| Situation | Response |
| --- | --- |
| Lateral error exceeds 70% of the side clearance during entry | Stop the forward reference and re-centre; if not recovered in 5 s, back out and retry (twice), then take the next slip |
| Tine lines lost (spray, pitch) | Hold the last slip-frame estimate on IMU and odometry for up to 2 s, then back out |
| Banner or beacon unreadable after one pass | One more slow pass; then decide on available evidence with the fallback order above |
| Wind pushing across the slip mouth | Disturbance cancellation holds the line; entry speed drops to 0.1 m/s when b̂ is large |

## Mission executive, safety and degraded modes

A behaviour tree orders the tasks, a time-budget manager decides what still fits, and every task skill runs as a separate ROS 2 action server so a crashing skill fails one task rather than the run. Safety is layered so that each layer works even if every layer above it has failed.

### Behaviour tree

BehaviorTree.CPP v4 with live monitoring in Groot2. The tree only orchestrates; all real work happens in action servers. Trees are XML loaded at runtime, so a different task order for a different course is a config change, not a rebuild:

```xml
<root BTCPP_format="4">
  <BehaviorTree ID="Run">
    <ReactiveFallback>
      <ReactiveSequence>
        <SystemHealthy/>                       <!-- supervisor state is OK or DEGRADED-but-allowed -->
        <Sequence>
          <RetryUntilSuccessful num_attempts="2">
            <PassGates direction="entry"/>     <!-- Task 1, always first -->
          </RetryUntilSuccessful>
          <ForEachTask queue="{task_queue}">   <!-- budget manager pops the next task that still fits -->
            <Fallback>
              <Timeout msec="{task_timeout}">
                <RunTask task="{task}"/>       <!-- calls TransitChannel, SpeedLoop, Dock ... -->
              </Timeout>
              <SkipAndLog task="{task}"/>
            </Fallback>
          </ForEachTask>
          <PassGates direction="exit"/>        <!-- Task 1 exit gates for bonus points -->
          <StationKeep/>
        </Sequence>
      </ReactiveSequence>
      <SafeHold/>                              <!-- stop, station-keep, report -->
    </ReactiveFallback>
  </BehaviorTree>
</root>
```

Two details make this robust:

- **Idempotent task nodes.** Completed tasks are recorded on the blackboard, and each task node returns success immediately if its task is already done. If a health fault interrupts the run and clears, the sequence restarts but skips straight to the first unfinished task.
- **Skills own their recovery.** Retries, re-scans and fallbacks inside a task (described in each task section) live in the skill, so the tree stays small enough to read during a run.

### Time-budget manager

Before each task, the manager checks: remaining run time ≥ the task's 90th-percentile duration from practice logs + time to reach and pass the exit gates (planned distance ÷ cruise speed + 20%). Tasks that no longer fit are dropped; among those that fit, the next is the one with the most expected points per second, including travel time from the boat's current position. The run length and points per task are configuration, filled in when the final handbook is released.

### Skills (action servers)

| Skill | Used by | Core primitive |
| --- | --- | --- |
| `PassGates` | Task 1 entry and exit | Gate geometry + path follow |
| `TransitChannel` | Task 2 | Gate chaining + channel walls |
| `SurveyField` | Task 2 | Inward-looking perimeter loop + coverage |
| `Orbit` | Task 2 green beacons | Measured 360° orbit |
| `SpeedLoop` | Task 3 | Teardrop with radius from speed limits |
| `Dock` | Task 5 | Slip model + slip-frame control |
| `NavigateTo` | All transits | Nav2 Smac planner + MPPI |
| `StationKeep` | All waits | DP with a fixed reference |

### Safety layers

1. **Hardware:** onboard and wireless e-stops cut propulsion and actuator power through the contactor, independent of all software.
2. **Pixhawk:** if RC overrides stop for \~0.5 s, control returns to the RC transmitter, whose own loss means zero thrust.
3. **Collision guard** (separate process): reads raw LiDAR directly, not the tracker, and clips any commanded velocity that would bring the hull within 0.5 m of a point inside a 1.5 s horizon. A wrong world model cannot cause a collision through it.
4. **Geofence:** a course polygon loaded from the day's config is lethal in the costmap, and the guard stops the boat if the boundary is crossed anyway.
5. **Supervisor:** watches every node's heartbeat and topic rates, the localization health state and thruster saturation, and selects a degraded mode.

### Degraded modes, decided in advance

| Failure | Detected by | Response |
| --- | --- | --- |
| LiDAR lost | Supervisor (no scans for 0.5 s) | Camera-only tracking with stereo ranging; speed limit halved; guard switches to stereo depth; docking aborted |
| Camera lost | Supervisor | Tasks needing colour or digits are skipped; return through stored exit gates by map |
| GNSS lost | Localization health | Map frame coasts on IMU and last velocity for 30 s; tasks that are slip- or gate-relative continue; then station-keep |
| EKF disagrees with the Pixhawk's estimate | Localization health | Stop, station-keep, flag in the log |
| Thrust saturated for > 3 s | Controller status | Reduce speed references; if holding position, turn bow into the disturbance |
| Jetson crash | Pixhawk override timeout | RC transmitter regains control |
| Skill crash or timeout | Behaviour tree | Skip the task, continue the queue |

### Moving obstacles

The patrol boat and other teams' boats are tracks with velocity from the IMM. MPPI scores candidate trajectories against their predicted positions over its horizon, and the collision guard handles anything that moves faster than the planner can react.

## Software directory architecture

One Git repository holds a ROS 2 Jazzy workspace of 16 packages, split by responsibility so that each layer can be tested, replaced or replayed alone. Fast or safety-critical code is C++; task logic, reporting and tooling are Python.

> *Diagram "System data flow" (8 layers) is interactive in the live document; not reproduced here.*

Estimation feeds pose both to perception and directly to control, so a stalled perception pipeline can never freeze the controller.

### Repository tree

```text
asv/
├── docker/
│   ├── Dockerfile.jetson          # JetPack 7.2 base, ROS 2 Jazzy, TensorRT 10
│   ├── Dockerfile.dev             # x86 image for laptops and CI (same packages)
│   └── compose.yaml               # profiles: boat, sim, replay
├── .github/workflows/ci.yaml      # build, unit tests, log-replay regression
├── docs/                          # this architecture, interface specs, run checklists
├── scripts/                       # udev install, chrony+PPS setup, flashing, calibration
├── models/                        # ONNX models; TensorRT engines are built on the Jetson
├── data/                          # dataset manifests and labelling configs (not raw data)
└── src/
    ├── asv_interfaces/            # all custom msg / srv / action definitions
    ├── asv_description/           # URDF/xacro, sensor extrinsics, hull geometry
    ├── asv_bringup/               # launch files, layered config, udev rules
    │   └── config/
    │       ├── boat/              # mass, thrust maps, gains, extrinsics (per hull)
    │       ├── course/            # geofence polygon, start-area hint (per course)
    │       └── day/               # task queue, run length, report endpoint (per day)
    ├── asv_drivers/               # C++
    │   ├── um982_driver/          # Unicore parser: fix, heading, Doppler velocity, PPS status
    │   ├── attitude_tf/           # base_footprint -> base_link at 200 Hz from VN-200
    │   └── safety_mcu_bridge/     # e-stop state, battery voltage and current
    ├── asv_localization/          # C++ + config
    │   ├── gnss_frontend/         # epoch timing, lever arm, datum, heading convention
    │   ├── localization_monitor/  # NIS checks, cross-checks, health state
    │   └── config/                # ekf_odom.yaml, ekf_map.yaml
    ├── asv_perception/            # C++ composable nodes
    │   ├── detector_trt/          # horizon-band tiling, TensorRT inference, NMS
    │   ├── beacon_classifier/     # halo colour classifier with temporal voting
    │   ├── camera_ranging/        # stereo + water plane + known size -> 3D with covariance
    │   └── lidar_pipeline/        # deskew, level, water/self removal, clustering, line fits
    ├── asv_world_model/           # C++
    │   ├── tracker/               # IMM-EKF tracks, Hungarian association, class belief
    │   ├── semantic_map/          # gates, channel, debris field, marina and slips
    │   └── costmap_layers/        # Nav2 plugins: tracks, channel walls, hazards, geofence
    ├── asv_control/               # C++, real-time process
    │   ├── dp_observer/           # wave filter + disturbance Kalman filter
    │   ├── wave_estimator/        # wave peak frequency from VN-200 spectrum
    │   ├── dp_controller/         # feedforward + disturbance cancel + PID
    │   ├── thrust_mapper/         # N -> normalized, saturation polytope, slew limits
    │   └── mavros_output/         # RC override at 50 Hz, mode and arming checks
    ├── asv_guidance/              # C++
    │   ├── reference_generator/   # moving reference: path, orbit, teardrop, hold
    │   └── slip_relative_estimator/  # slip-frame pose from LiDAR for docking
    ├── asv_planning/              # Nav2 configs (Smac, MPPI omni model) and wrappers
    ├── asv_safety/                # C++, isolated process
    │   ├── collision_guard/
    │   ├── geofence/
    │   └── supervisor/
    ├── asv_skills/                # Python action servers, one module per skill
    ├── asv_mission/               # BehaviorTree.CPP executive, custom nodes, trees/*.xml,
    │                              #   time-budget manager
    ├── asv_comms/                 # reporter (protocol adapter), heartbeat, zenoh bridge config
    ├── asv_sim/                   # Gazebo Harmonic worlds (VRX-based), boat model, course generator
    └── asv_tools/                 # system ID, log replay harness, metrics, dataset export
```

### Custom interfaces (`asv_interfaces`)

| Kind | Name | Carries |
| --- | --- | --- |
| msg | `TrackedObject`, `TrackedObjectArray` | Track id, class probabilities, position and covariance, velocity, existence probability, attributes (beacon colour, digit, height) |
| msg | `Gate`, `GateArray` | Red and green track ids, midpoint, normal, width, confidence, passed flag |
| msg | `Channel`, `DebrisField` | Ordered gates and walls; field polygon and coverage |
| msg | `Marina`, `Slip` | Piers, slip polygons, slip frame pose, P(green), P(red), P(occupied), digit probabilities |
| msg | `Reference` | Desired pose, velocity, acceleration, heading mode, wave-attenuation flag |
| msg | `DPObserverState`, `ControlStatus` | Low-frequency pose and velocity, disturbance estimate, ω0; errors and saturation |
| msg | `GateEvent`, `TaskReport`, `SystemHealth` | Gate crossings with time and position; task results; health and degraded mode |
| action | `PassGates`, `TransitChannel`, `SurveyField`, `Orbit`, `SpeedLoop`, `Dock`, `StationKeep` | One per skill, with feedback for Groot2 and logs |
| srv | `SetDatum`, `SetControlMode`, `ResetTracker` | Operational controls |

Standard messages are used wherever they fit: `sensor_msgs`, `nav_msgs`, `geometry_msgs`, `vision_msgs` for detections.

### Processes and priorities

| Process | Contents | Why separate |
| --- | --- | --- |
| Drivers | VN-200, UM982, attitude TF, safety MCU bridge, MAVROS | Hardware faults stay contained |
| Perception | OAK-D, detector, beacon classifier, ranging, LiDAR pipeline | One component container: images and clouds pass zero-copy |
| Estimation and world | `gnss_frontend`, both EKFs, monitor, tracker, semantic map | Shares state at high rate |
| Control | Observer, wave estimator, controller, thrust mapper, output, reference generator | Real-time priority on pinned cores; nothing else can starve it |
| Safety | Collision guard, geofence, supervisor | Survives a crash in any other process |
| Planning | Nav2 planner and controller servers | Standard Nav2 lifecycle |
| Mission | Behaviour tree, skills | A failed skill cannot touch control or safety |
| Comms and logging | Reporter, heartbeat, zenoh bridge, MCAP recorder | Link problems never block autonomy |

On the boat, ROS 2 traffic stays local on Cyclone DDS. Only an allowlist of topics crosses the Wi-Fi link to shore through `zenoh-bridge-ros2dds`, because DDS discovery over a lossy radio link is unstable. udev rules give every device a fixed name (`/dev/asv/um982`, `/dev/asv/vn200`) so USB order never matters.

## Testing, simulation and build order

Every stage is proven three ways before the next one starts: unit tests on the maths, replay of recorded runs, and on-water trials. Each on-water run is recorded in full (MCAP), and any run that goes wrong becomes a permanent regression test.

### Three test layers

- **Unit tests:** gate geometry, teardrop lengths, orbit angle counting, tracker association, thrust saturation polytope, observer convergence on synthetic wave signals.
- **Log replay:** recorded sensor data is played through perception, tracker and semantic map in CI, and outputs are compared with labelled truth (gate positions, slip choice, beacon colour). This is how perception changes are judged, not by watching the boat.
- **Simulation:** Gazebo Harmonic with VRX's wave, wind and buoyancy models, our identified boat model, and generated RoboBoat course layouts (randomized buoy positions, beacon colours, slip states). The same launch files run with `sim:=true`. Simulation is for logic and control structure; final gains come from water.

### Build order

1. **Foundation:** Docker image, udev rules, interfaces, URDF with measured sensor positions, PPS time sync, an always-on recorder. Exit when a 10-minute drive is recorded with every sensor on one clock.
2. **Move safely:** e-stops, ArduPilot OmniX and Motor Test, MAVROS output with override timeout, collision guard. Exit when RC takeover and a Jetson kill both stop the boat on the water.
3. **Know where we are:** UM982 driver, `gnss_frontend`, both EKFs, health monitor. Exit when a recorded loop closes within 1 m and heading agrees with the Pixhawk within 2°.
4. **Identify and control:** bollard, coast-down and step tests; fit M and D; DP observer and controller. Exit when station keeping meets the targets (0.3 m, 3° RMS) in the roughest water available, and a square path is tracked within 0.3 m.
5. **See:** collect data from stages 3–4, train the detector, LiDAR pipeline, ranging, tracker, semantic map. Exit when replay finds every gate in ten recorded runs with no false gates.
6. **Tasks:** `PassGates` (Task 1), then `TransitChannel`, `SurveyField` and `Orbit` (Task 2), then `SpeedLoop` (Task 3), then `Dock` (Task 5). Each in simulation, then on a mock course on water.
7. **Compete:** behaviour tree, time-budget manager, reporter and heartbeat, then full timed mock runs with randomized layouts.

The Harbor Alert task and the delivery actuators slot in later as new skills without touching any lower layer.

## Open questions and sources

The design is fixed except for these points, which only the organisers or our own tests can settle.

- [ ] **2027 venue and water:** the 2026 event was at Nathan Benderson Park, a lake. Confirm the 2027 site and measure its typical wave height and period; ω0 and the control bandwidth depend on it.
- [ ] **Final 2027 handbook:** task definitions, run length and points per task feed the time-budget manager.
- [ ] **Communications protocol** for task reports and heartbeat (only the reporter node changes).
- [ ] **Definition of "docked":** fully inside the slip, touching the backbone, or a hold time? Is contact with tines allowed?
- [ ] **"Lowest number available" across both piers** or within one pier?
- [ ] **Hull beam** of our boat, which sets the slip side clearance and the Task 1 passage test.
- [ ] **Local RTK base station** legality during runs (an optional accuracy upgrade only).
- [ ] **Measured performance:** v\_max, a\_lat, thrust maps and M, D from the identification tests replace every approximate number in this doc.

### Sources

- RoboBoat 2026 Team Handbook (project file), sections 3.2 and 3.4–3.5: task elements and run rules.
- [NVIDIA JetPack 7.2.1 release notes](https://developer.nvidia.com/embedded/jetpack/downloads/archive-7.2.1.md): Ubuntu 24.04, CUDA 13.2, TensorRT 10.16 on Orin.
- [Hassani, Pascoal, Aguiar, Athans: multiple-model adaptive wave filter for DP](https://paginas.fe.up.pt/%7Eapra/publications/CAMS10.pdf): low/wave-frequency separation, bias model.
- [USV station keeping under current and wind (arXiv 1702.04941)](https://arxiv.org/pdf/1702.04941): PD, backstepping and sliding mode compared at sea; sway windup.
- [ASV station keeping with NN-model MPC (arXiv 2310.07892)](https://arxiv.org/pdf/2310.07892): solver speed and sensor quality limits.
- [FAU thesis: low-level USV controller with an environmental disturbance observer](https://fau.isle.flvc.org/node/67232): PD plus nonlinear disturbance observer on a fully actuated catamaran.
- [ArduPilot forum: omni vehicle lateral movement](https://discuss.ardupilot.org/t/setup-and-horizontal-movement-of-the-omni-vehicle-rover-4-1-3/81002): lateral motion only in MANUAL.
- [MIT Arcturus RoboBoat 2026 TDR](https://robonation.org/app/uploads/sites/3/2026/02/TDR_MITArcturus_RB2026.pdf): moving setpoint, glare errors, yellow buoy range.
- [Cornell AutoBoat RoboBoat 2026 TDR](https://robonation.org/app/uploads/sites/3/2026/02/TDR_CornellAutoBoat_RB26.pdf): convex-hull speed loop, three-stage docking.
