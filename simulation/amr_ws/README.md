# MCT443s Autonomous Mobile Robot (AMR) — ROS 2 & Gazebo Simulation

Complete ROS 2 Jazzy + Gazebo Harmonic simulation stack for the **MCT443s Design of Autonomous Systems** course project:
- **Task 1 (Lane Following):** Straight `10 m × 40 cm` black-tape single-lane track.
- **Task 2 (Obstacle Avoidance with Lane Switching):** Straight `10 m` two-lane (`40 cm` each) black-tape track with obstacles in the right lane (`4 m`) and left lane (`8 m`), triggered dynamically by the ultrasonic sensor.

---

## Current controller and localization

The active build uses PID for normal lane following and Pure Pursuit for Task 2 lane changes and final approach. Localization uses fixed-weight wheel and IMU fusion. Launch with `bash run.sh task2 esp32 rviz` after building. The existing launch commands select this controller automatically.

Current trial folders under `verification/pid_pursuit/` contain the report, logs and MCAP bag for each run. The earlier `verification/fusion/` results used the previous steering law. The six-run report and video predate the switch to complementary localization.

To repeat one test, choose a new recording directory and run from the workspace root.

```bash
export VERIFY_DIR="$PWD/verification/pursuit_repeat"
bash verify_simulation.sh task2 esp32 186 clean "$VERIFY_DIR/bag"
unset VERIFY_DIR
```

## Previous EKF verification

The simulation report, two-task demonstration, live RViz and rqt_graph captures, JSON measurements and raw ROS 2 recordings are under `verification/`. Use `final1/` for Task 1 and `final2/` for Task 2. These directories each contain three consecutive clean trials. The other directories preserve development trials, including runs with teardown failures. Never use these as replacements for individual scored trials.

### Reproduce a series

Use ROS 2 Jazzy, Gazebo Harmonic, their Python bindings, rosbag2 MCAP, OpenCV and NumPy. From this directory run the following commands. Choose a fresh series name each time. The shell runner starts the next process immediately after the previous one exits.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_description
source install/local_setup.bash
python3 -m unittest discover -s tools
bash verify_series.sh my_series clean
python3 tools/series_report.py verification/my_series verification/my_series --out verification/my_series/results.json
```

To recheck the delivered bags without launching Gazebo, run the following command.

```bash
python3 tools/series_report.py verification/final1 verification/final2
```

Each run folder contains a bag, processed camera frames named by simulation time, a controller log and an evaluation report. The attempts file records task, trial, Unix start and end times, turnaround seconds and exit status. A zero status indicates success. Controller execution time uses elapsed wall time and excludes launch and shutdown. A slow host can increase the measured time. Replay sorts data by sensor time and checks filtered TF against the odometry messages.

### Acceptance criteria and scope

- The tape extends from x = 0 to 10 m. The project does not specify a vehicle reference point for scoring. This implementation uses the base_link origin. The URDF starts at world x = 0.15 m. The shared travel target adds 50 mm to the nominal 9.85 m to cover the 10 mm control tolerance and modest wheel over-read.
- A controller completion message alone is insufficient. Gazebo must show a final x of at least 10.0 m, with translation under 2 mm and yaw change under 0.01 rad across the sampled stop window. This verifies the base origin, not full rear clearance.
- The verifier rejects missing localization coverage, modeled tape contact, missing task transitions, overlapping obstacle envelopes, launch errors and evaluator errors. The series audit also checks sensor observations at both lane changes, replay coverage and the five-minute interval. Tape contacts are sampled. A planned center crossing during the lane-change states is excluded.
- Gazebo limits wheel-drive acceleration to +1.6 and −2.5 m/s² to reduce wheel-to-chassis disagreement during abrupt commands. Watchdog and stop requests still command zero. The localization node does not receive Gazebo truth.
- ROS nodes and the evaluator allow callbacks to return before tearing down their contexts. The verifier pauses the world, signals the launch parent once and checks the log. The earlier direct Gazebo server-stop attempt raced simulator teardown and was removed.

### Live demonstration

Launch `ros2 launch amr_description autonomous.launch.py task:=task2 vision:=esp32 viewer:=rviz` in a sourced terminal. In a second sourced terminal on the same ROS domain, run `rqt_graph` and refresh after the controller appears. Use the active topics view. For a direct check, inspect `ros2 topic info /odometry/filtered -v`, `ros2 topic echo /navigation_state` and `ros2 topic echo /obstacle_distance`. The graph shows the bridge supplying localization, lane detector and ultrasonic converter. Point out the obstacle events before each change, the return to the right lane, the path and the final stop. RViz shows sensor and pose data. The video plots recorded Gazebo world positions against synchronized simulation camera frames.

---

## Folder Structure

```text
amr_ws/
├── README.md
├── run.sh                              # One-command GUI launcher (Gazebo + optional RViz2 / RQT)
├── verify_simulation.sh                # Headless end-to-end verification + tape-touch/clearance audit
├── tools/
│   └── evaluate_sim.py                 # Telemetry collector & wheel-to-tape-touch auditor
└── src/amr_description/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── sim_320x240_near.json       # Near IPM calibration (0.35–0.85 m, lookahead 0.45 m)
    │   └── sim_320x240_far.json        # Far IPM calibration  (0.35–1.70 m, lookahead 1.20 m)
    ├── launch/
    │   ├── simulation.launch.py        # Gazebo world, URDF spawn, ros_gz_bridge, ultrasonic converter
    │   ├── autonomous.launch.py        # Full autonomous stack (perception, localization, control, driver, viewer)
    │   └── amr.launch.py               # Minimal empty-world robot preview
    ├── meshes/                         # Lower & upper chassis CAD STLs
    ├── rviz/
    │   └── camera_view.rviz            # 3D robot, fused path, environment markers, and 3 live camera panels
    ├── urdf/
    │   └── robot.urdf                  # Differential-drive robot (27.6 cm width), camera, IMU, ultrasonic
    ├── worlds/
    │   ├── task1.sdf                   # Single-lane 10 m × 40 cm black-tape track
    │   └── task2.sdf                   # Dual-lane 10 m track + Obstacle 1 (4 m, right) + Obstacle 2 (8 m, left)
    └── scripts/
        ├── esp32_cam_vision/           # Bundled ESP32-CAM V1 IPM lane detector (vision.py, stream.py)
        ├── esp32_vision_node.py        # Dual-lookahead 320x240 JPEG camera lane detector (default)
        ├── lane_detection.py           # Legacy OpenCV row-sampling lane detector (vision:=legacy)
        ├── ultrasonic_converter.py     # Converts Gazebo LaserScan cone to sensor_msgs/Range
        ├── obstacle_detection.py       # Hysteresis obstacle detector (<= 1.70 m trigger, >= 1.90 m clear)
        ├── localization.py             # Fixed-weight wheel and IMU fusion
        ├── environment_representation.py # Semantic /environment/state JSON + RViz MarkerArray
        ├── decision_making.py          # Task 2 sensor-triggered lane-switching FSM
        ├── controller_task1.py         # Task 1 PID + heading + IMU final-approach controller
        ├── controller_task2.py         # Task 2 PID lane following + direct Pure Pursuit lane change & final approach
        └── robot_driver.py             # Differential-drive kinematics, slew-rate limiter, & deadman watchdog
```

---

## ROS 2 System Architecture

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(DiffDrive, Camera, IMU, Ultrasonic)"]
    GZ -->|/camera/image_raw| VIS["esp32_vision_node\n(Dual-Lookahead 320x240)"]
    GZ -->|/ultrasonic/scan| USC["ultrasonic_converter"]
    USC -->|/ultrasonic/front| OBS["obstacle_detection"]
    GZ -->|/odom & /imu| LOC["localization\n(IMU + Odom Fusion)"]

    VIS -->|/lane_error, /heading_error,\n/lane_detected, /vision/lane| CTRL["controller_task1 /\ncontroller_task2"]
    VIS -->|/vision/lane| ENV["environment_representation"]
    OBS -->|/obstacle_detected,\n/obstacle_distance| FSM["decision_making\n(Task 2 FSM)"]
    OBS -->|/obstacle_*| ENV
    LOC -->|/odometry/filtered| FSM
    LOC -->|/odometry/filtered| CTRL
    LOC -->|/odometry/filtered| ENV
    FSM -->|/navigation_state,\n/target_lane, /emergency_stop| CTRL
    FSM -->|/target_lane, /navigation_state| VIS

    CTRL -->|/cmd_vel_controller| DRV["robot_driver\n(Diff-Drive Kinematics & Watchdog)"]
    FSM -->|/emergency_stop| DRV
    DRV -->|/cmd_vel| GZ
    DRV -->|/wheel_cmd| LOG["Telemetry / RViz2"]
    ENV -->|/environment/markers,\n/environment/state| LOG
    LOC -->|/localization/path, /robot_pose| LOG
```

### Key Topics
| Topic | Type | Publisher | Purpose |
| --- | --- | --- | --- |
| `/camera/image_raw` | `sensor_msgs/Image` | `ros_gz_bridge` | Virtual front camera (`640 × 480`, 30 Hz) |
| `/camera/processed` | `sensor_msgs/Image` | `esp32_vision_node` | `320 × 240` JPEG-simulated ESP32 view with overlay |
| `/camera/birdseye` | `sensor_msgs/Image` | `esp32_vision_node` | Inverse-perspective bird's-eye lane grid |
| `/vision/lane` | `std_msgs/String` | `esp32_vision_node` | V1 JSON lane report + dual-lookahead fusion status |
| `/lane_error`, `/heading_error`, `/lane_detected` | `Float32`, `Float32`, `Bool` | `esp32_vision_node` | ROS-convention (+left) lateral/heading lane errors |
| `/ultrasonic/front` | `sensor_msgs/Range` | `ultrasonic_converter` | Front obstacle distance (`0.02–4.0 m`, 15° FOV) |
| `/obstacle_detected`, `/obstacle_distance` | `Bool`, `Float32` | `obstacle_detection` | Hysteresis obstacle trigger (`<= 1.70 m` / `>= 1.90 m`) |
| `/odometry/filtered`, `/robot_pose`, `/localization/path` | `Odometry`, `PoseStamped`, `Path` | `localization` | IMU + wheel-odometry fused pose & RViz trail |
| `/environment/markers`, `/environment/state` | `MarkerArray`, `String` | `environment_representation` | Live 3D lane lines, obstacle box, HUD, & JSON state |
| `/navigation_state`, `/target_lane`, `/emergency_stop` | `String`, `Int32`, `Bool` | `decision_making` | Task 2 FSM state & safety stop |
| `/cmd_vel_controller` | `geometry_msgs/Twist` | `controller_task1/2` | Desired chassis `(v, ω)` from motion controller |
| `/cmd_vel`, `/wheel_cmd` | `Twist`, `Float32MultiArray` | `robot_driver` | Safe kinematically-limited chassis & `[ω_L, ω_R]` commands |

---

## Mathematical Models & Algorithms

### 1. Differential-Drive Kinematics (`robot.urdf`, `robot_driver.py`)
- Wheel separation: $L = 0.248\text{ m}$, wheel radius: $r = 0.0325\text{ m}$, total outer width: $0.276\text{ m} \le 0.30\text{ m}$.
- **Forward kinematics:**
  $$v = \frac{r(\omega_R + \omega_L)}{2}, \quad \omega = \frac{r(\omega_R - \omega_L)}{L}, \quad \dot{x} = v\cos\theta, \quad \dot{y} = v\sin\theta, \quad \dot{\theta} = \omega$$
- **Inverse kinematics:**
  $$\omega_L = \frac{v - \frac{L}{2}\omega}{r}, \quad \omega_R = \frac{v + \frac{L}{2}\omega}{r}$$
- Proportional wheel saturation (`max_wheel_rad_s = 21.0 rad/s` ≈ `200 RPM`, respecting physical `210 RPM` / `21.99 rad/s` no-load DC motors with `r = 0.0325 m`) preserves turning curvature, combined with acceleration limiting (`1.6 m/s²`) and a `0.45 s` watchdog.

### 2. Complementary wheel and IMU fusion

`localization.py` consumes wheel pose differences and the latest unused IMU orientation at or before each wheel timestamp. Stationary startup samples align heading. Gyro z advances the measurement to wheel time when available. Samples older than 30 ms are skipped. Missing IMU measurements leave the wheel prediction unchanged.

`complementary.py` predicts yaw from the previous fused heading and the wheel turn. It adds `(1 - odom_yaw_weight) * wrap(aligned_imu_yaw - predicted_yaw)` and wraps the result. The default wheel weight is 0.15, giving a fixed 85% correction toward the IMU. Signed wheel travel is integrated at the midpoint of the old and new fused headings. The 39.5 mm axle offset converts the result to base_link. The ROS topics and TF frames are unchanged.

The pose covariance fields use fixed nominal variances (0.002 m² per horizontal axis and 0.001 rad² for yaw). There is no adaptive gain or statistical outlier rejection. The estimator cannot independently correct longitudinal drift from wheel slip. Camera measurements enter the controller separately. Restart the node after resetting simulation time.

### 3. Dual-Lookahead Camera Perception (`esp32_vision_node.py`)
- Downscales frames to `320 × 240` JPEG (Q=80) to match the physical OV3660 ESP32-CAM RTSP stream.
- Runs two inverse-perspective bird's-eye detectors in parallel (`~17 ms` combined):
  - **Near (`0.35–0.85 m`, lookahead `0.45 m`):** High pixel resolution for precise lateral centering and continuity up to `x = 9.27 m` before the 10 m tape ends.
  - **Far (`0.35–1.70 m`, lookahead `1.20 m`):** Sees all three boundaries in Task 2 for unambiguous `left`/`right` lane verification and low-noise heading estimation.

### 4. Motion Control (`controller_task1.py`, `controller_task2.py`)
- **Lane following at 50 Hz** uses PID lateral correction, heading feedback and IMU yaw-rate damping. Both tasks cruise at 0.62 m/s. Task 1 retains its IMU and odometry finish routine.
- **Task 2 lane changes (direct Pure Pursuit, no quintic polynomial)** start on obstacle detection (`<= 1.70 m`). Pure Pursuit steers directly toward a lookahead point on the target lane center at 0.52 m/s using an error-adaptive forward preview: `0.65 m` when far from the target lane (`|dy| >= 0.40 m`) for a smooth entry, tightening linearly to `0.35 m` near the target center for crisp alignment. The FSM returns to PID once position (`<= 2.5 cm`), heading (`<= 0.10 rad`), and progress (`>= 1.20 m`) checks pass.
- **Task 2 final approach** begins in `FOLLOW_RIGHT_FINAL` within `1.80 m` of the target (after PID stabilizes exit yaw using camera vision). The estimated lane center initializes directly from valid camera vision and is smoothed exponentially (`0.85/0.15`), holding the last valid estimate after tape ends. Pure Pursuit tracks that lane center using a `0.75 m` forward preview and smooth square-root braking (`<= 0.60 m/s`).
- **Geometry** uses the drive axle 39.5 mm behind `base_link`. For target displacement `(dx, dy)` in odom coordinates, the robot-relative lateral component is `dy cos(yaw) − dx sin(yaw)`. The angular command is `2 v * lateral / (dx² + dy²)`, clamped to `1.40 rad/s` before `robot_driver` enforces the 210 RPM wheel limits.
- **Tuning** uses controller parameters `change_preview_far_m` (`0.65`), `change_preview_near_m` (`0.35`), `final_preview_m` (`0.75`), and `axle_to_base_m` (`0.0395`).

---

## Prerequisites & Build

Tested on **Ubuntu 24.04**, **ROS 2 Jazzy**, and **Gazebo Harmonic (`gz sim 8.11`)**.

```bash
cd amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_description
```

---

## Running the Simulation

### Interactive GUI (Gazebo + optional RViz2 / RQT)
```bash
# Task 1 (single-lane following) with ESP32 dual-lookahead vision
bash run.sh task1 esp32

# Task 2 (obstacle avoidance + lane switching) with RViz2 (3D markers + 3 camera panels)
bash run.sh task2 esp32 rviz

# With rqt_image_view or both RViz2 and RQT
bash run.sh task2 esp32 rqt
bash run.sh task2 esp32 both

# Legacy OpenCV row-sampling detector comparison
bash run.sh task1 legacy rviz
bash run.sh task2 legacy rviz
```

### Inspecting the ROS 2 Node Graph (`rqt_graph`)
While `run.sh` is running (uses `ROS_DOMAIN_ID=168`), open a second terminal:
```bash
source /opt/ros/jazzy/setup.bash
ROS_DOMAIN_ID=168 rqt_graph
```

### Automated Headless Verification & Tape-Touch Audit
```bash
bash verify_simulation.sh task1 esp32 175
bash verify_simulation.sh task2 esp32 176
```

---

## Latest Verified Results — Complementary Fusion + PID + Direct Pure Pursuit (`320 × 240` JPEG · 210 RPM Limit)

| Metric | Task 1 (clean) | Task 2 (clean) | Task 2 (noisy) |
| --- | ---: | ---: | ---: |
| Finish verified (`x >= 10.0 m`, stable stop) | ✅ (`10.051 m`) | ✅ (`10.054 m`) | ✅ (`10.037 m`) |
| **Execution time** | **16.30 s** | **17.50 s** *(combined: 33.80 s)* | **17.50 s** |
| **Outer / middle tape touches** | **0** / N/A | **0** / **0** | **0** / **0** |
| **Minimum outer tape margin** | **50.7 mm** | **41.2 mm** | **36.2 mm** |
| **Obstacle clearances (Obs 1 / Obs 2)** | N/A | **147.3 mm** / **145.9 mm** | **143.5 mm** / **151.4 mm** |
| **Position RMSE vs Gazebo ground truth** | **0.007 mm** | **0.41 mm** | **8.96 mm** |
| **Peak commanded wheel speed** | `19.08 rad/s` (182 RPM) | `19.76 rad/s` (189 RPM) | `19.84 rad/s` (189 RPM) |
| **Automated unit tests** | 17 / 17 passed | 17 / 17 passed | 17 / 17 passed |

---

## Historical results before the lab changes (`esp32` Dual-Lookahead `320 × 240` JPEG · 210 RPM Motor Limit)

| Metric | Task 1 | Task 2 |
| --- | --- | --- |
| Gazebo progress at stop (9.85 m target) | 9.849 m | 9.850 m |
| Execution time | 16.20 s | 17.42 s |
| Peak commanded wheel speed | 19.08 rad/s | 19.12 rad/s |
| Outer tape touches and minimum sampled margin | 0 · 50.7 mm | 0 · 51.0 mm |
| Middle tape touches while following | N/A | 0 |
| Estimated obstacle clearances | N/A | 134.5 mm and 133.4 mm |
| Vision rate and mean processing time | 27.00 Hz · 17.18 ms | 27.63 Hz · 18.00 ms |
| Position RMSE against Gazebo | 0.96 mm | 0.76 mm |
| Peak position error | 0.97 mm | 1.36 mm |

One closed-loop run per task. The evaluator interpolates native Gazebo model poses at filtered odometry timestamps over 0.02–9.80 m of forward progress. This excludes startup and braking at the finish. Error is relative to the starting pose. Missing or incomplete reference coverage fails verification. Tape and clearance metrics use sampled geometry.

On a separate replay of the same 856 Task 2 wheel timestamps, the original filter gave 8.17 mm position RMSE, the original filter with the axle correction gave 0.80 mm, and the timestamp-aligned EKF with that correction gave 0.78 mm. Heading RMSE fell from 0.561 to 0.055 mrad. Task 1 stayed at 0.96 mm position RMSE. No hardware accuracy is implied.

Run from the workspace root with ROS Jazzy and the Gazebo Harmonic Python transport and message bindings available.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_description
python3 tools/test_localization.py
bash verify_simulation.sh task1 esp32
bash verify_simulation.sh task2 esp32
```

## Lab integration and historical noise trials

The localization node owns the planar transform `odom → base_link`. Gazebo publishes raw `wheel_odom → wheel_axle` on a separate branch. The static transform `odom → wheel_odom` places the initial axle 39.5 mm behind the initial base. The robot state publisher supplies the sensor frames. Apply the axle correction only once.

Clean simulation remains the default. Pass `noise:=true` to autonomous.launch.py to route ideal inputs through sensor_noise.py. This injects 1024 ticks/revolution quantization, opposite 0.1% wheel scale errors, 0.2% wheel scatter, 2% wheel over-read for the last 25 cm of each 3 m, 0.003 rad yaw scatter, 0.005 rad/s rate scatter and 0.0005 rad/s integrated bias. These are illustrative assumptions. The slip model changes sensor readings only. Ground contact physics are unchanged.

Keep the vehicle still during startup. The noisy launch enables `integrated_heading` to estimate drift from stationary gyro data. Leave it disabled for externally referenced orientations. The filter cannot correct every longitudinal slip event with heading alone.

| Trial | Live position RMSE | Offline RMSE | Minimum outer margin | Time |
|---|---:|---:|---:|---:|
| Task 1 clean | 0.96 mm | 0.96 mm | 50.7 mm | 16.70 s |
| Task 1 noisy | 18.08 mm | 18.11 mm | 37.8 mm | 16.24 s |
| Task 2 clean | 14.26 mm | 14.26 mm | 50.9 mm | 17.58 s |
| Task 2 clean repeat | 0.63 mm | 0.63 mm | 51.0 mm | 17.44 s |
| Task 2 noisy | 9.00 mm | 9.13 mm | 42.3 mm | 17.40 s |

All five runs completed without sampled tape contacts. The first clean Task 2 run developed a forward error near 5.93 m as wheel travel dropped sharply. The peak was 23.15 mm. The discrepancy did not recur on repeat. Its cause remains unresolved. Before startup calibration, noisy Task 1 stopped at 8.19 m and noisy Task 2 crossed the tape. Those recordings are in `bags/initial`. Several other ROS nodes still log exceptions on shutdown after evaluation.

### Record and replay

Use a new bag directory for each recording. The last argument is optional. Reports go to `log/verify_<task>_<vision>_<mode>/report.json`. The verifier exits with an error on incomplete coverage, task timeout or sampled tape contact.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_description
python3 -m unittest discover -s tools
bash verify_simulation.sh task1 esp32 175 clean "$PWD/bags/new_clean"
bash verify_simulation.sh task2 esp32 176 noisy "$PWD/bags/new_noisy"
python3 tools/replay_localization.py bags/new_clean bags/new_noisy
```

MCAP recordings include wheel and IMU measurements, filtered poses, transforms, lane reports, navigation states when available and evaluation-only world poses. Raw images and drive commands are excluded. Replay reads locally without commanding the robot. It checks TF agreement and processes sensors in timestamp order. Live arrival order can differ. For these simulator bags positive IMU yaw variance identifies the integrated-drift profile. See `bags/comparison.json` for the measured replay values.

### Physical camera

See [the OV3660 calibration guide](tools/CAMERA.md) and [printable target](tools/OV3660-checkerboard.pdf). Use the physical calibration directory only after collecting actual camera images.
