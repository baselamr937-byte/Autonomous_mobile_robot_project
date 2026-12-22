# MCT443s Design of Autonomous Systems — Technical Report
**Ain Shams University — Faculty of Engineering (Mechatronics Engineering)**  
**Project:** Autonomous Mobile Robot (AMR) for Lane Following & Dynamic Obstacle Avoidance  
**Platform:** ROS 2 Jazzy · Gazebo Harmonic (`gz sim`) · Differential-Drive AMR  

---

## Executive Summary

This technical report presents the design, mathematical modeling, ROS 2 software architecture, perception, state estimation, motion control, and closed-loop simulation verification of an **Autonomous Mobile Robot (AMR)** developed for the **MCT443s Design of Autonomous Systems** course project. The system addresses two benchmark autonomous navigation tasks:

1. **Task 1 (Lane Following):** Autonomous tracking of a straight $10\text{ m} \times 40\text{ cm}$ black-tape single-lane track, maintaining lane centering, heading stability, and a controlled stop at the target distance.
2. **Task 2 (Obstacle Avoidance with Lane Switching):** Autonomous navigation along a $10\text{ m}$ dual-lane track ($40\text{ cm}$ per lane) containing two obstacles placed in the right lane ($x = 4\text{ m}$) and left lane ($x = 8\text{ m}$). Obstacle detection is triggered dynamically via an ultrasonic range sensor, executing smooth lane switches and returning to the right lane before finishing.

Across automated closed-loop verification trials (`pid_pursuit` and `final1`/`final2` series), the full autonomous stack achieved **0 sampled tape touches**, **0 collisions**, sub-millimeter clean localization accuracy, and completion times of **16.30 s (Task 1)** and **17.50 s (Task 2)** (combined **33.80 s**).

---

## End-to-End Autonomous Pipeline Overview

The complete autonomous software stack operates as a modular, real-time pipeline from simulated sensors in Gazebo Harmonic through perception, localization, decision-making, control, and kinematically limited actuation:

```mermaid
flowchart TB
    subgraph SIM["1. Gazebo Harmonic Simulation & Hardware Abstraction"]
        GZ["Gazebo World (task1.sdf / task2.sdf)\nDiffDrive + Camera + IMU + Ultrasonic"]
        BR["ros_gz_bridge & ultrasonic_converter\n(/camera/image_raw, /imu, /odom, /ultrasonic/front)"]
        NOISE["Optional sensor_noise.py (noise:=true)\nEncoder quantization, scale error, slip, gyro bias"]
        GZ --> BR --> NOISE
    end

    subgraph PERC["2. Perception Layer"]
        VIS["esp32_vision_node.py\n320×240 JPEG Q=80 + Dual-Lookahead IPM\nNear (0.45 m) + Far (1.20 m)"]
        OBS["obstacle_detection.py\nHysteresis Filter (<= 1.70 m trigger / >= 1.90 m clear)"]
        ENV["environment_representation.py\n3D RViz MarkerArray + /environment/state JSON"]
    end

    subgraph EST["3. State Estimation"]
        LOC["localization.py + complementary.py\nFixed-Weight Wheel + IMU Heading Fusion\n(wheel_weight = 0.15, 39.5 mm axle offset)"]
    end

    subgraph PLAN["4. Decision Making & Motion Control (50 Hz)"]
        FSM["decision_making.py (Task 2 FSM)\nWAITING → FOLLOW_RIGHT → CHANGE_LEFT →\nFOLLOW_LEFT → CHANGE_RIGHT → FOLLOW_RIGHT_FINAL → FINISHED"]
        CTRL["controller_task1.py / controller_task2.py\n• Lane Following: PID + Heading + IMU Damping\n• Lane Change & Final Approach: Direct Pure Pursuit"]
    end

    subgraph ACT["5. Actuation & Safety Layer (50 Hz)"]
        DRV["robot_driver.py\nDiff-Drive Inverse Kinematics, Slew-Rate Limiter\n21.0 rad/s (200 RPM) Cap, 0.45 s Watchdog, E-Stop"]
    end

    NOISE -->|/camera/image_raw| VIS
    NOISE -->|/ultrasonic/front| OBS
    NOISE -->|/odom & /imu| LOC

    VIS -->|/lane_error, /heading_error, /lane_detected| CTRL
    VIS -->|/vision/lane| ENV
    OBS -->|/obstacle_detected, /obstacle_distance| FSM
    OBS -->|/obstacle_*| ENV
    LOC -->|/odometry/filtered| FSM
    LOC -->|/odometry/filtered| CTRL
    LOC -->|/odometry/filtered| ENV

    FSM -->|/navigation_state, /target_lane, /target_lane_y| CTRL
    FSM -->|/target_lane, /navigation_state| VIS
    FSM -->|/emergency_stop| DRV

    CTRL -->|/cmd_vel_controller| DRV
    DRV -->|/cmd_vel| GZ
```

---

## 1. Robot Design

The robot platform is modeled in `src/amr_description/urdf/robot.urdf` using CAD STL meshes (`lower_chassis_gazebo.stl` and `upper_chassis_gazebo.stl`) to match the physical vehicle constraints (fitting comfortably inside a $40\text{ cm}$ lane with $\le 30\text{ cm}$ maximum outer width).

| Parameter / Component | Specification | Notes |
| :--- | :--- | :--- |
| **Drive Architecture** | Differential drive (2 rear driven wheels + caster) | Controlled via `/cmd_vel` |
| **Total Outer Width** | $0.276\text{ m}$ ($27.6\text{ cm}$) | Satisfies $\le 30\text{ cm}$ requirement for $40\text{ cm}$ lane |
| **Wheel Separation ($L$)** | $0.248\text{ m}$ ($y = \pm 0.124\text{ m}$) | Center-to-center track width |
| **Wheel Radius ($r$)** | $0.0325\text{ m}$ ($65\text{ mm}$ diameter) | Cylinder width $0.028\text{ m}$, mass $0.1\text{ kg}$ |
| **Axle-to-Base Offset ($d_{\text{axle}}$)** | $0.0395\text{ m}$ ($39.5\text{ mm}$) | Drive axle is at $x = -0.0395\text{ m}$ relative to `base_link` |
| **Chassis Mass & Inertia** | $1.5\text{ kg}$ | $I_{xx}=0.01156$, $I_{yy}=0.01061$, $I_{zz}=0.02155\text{ kg}\cdot\text{m}^2$ |
| **Motor Limits** | $210\text{ RPM}$ no-load ($21.99\text{ rad/s}$) | Software capped at $21.0\text{ rad/s}$ ($200\text{ RPM}$) |
| **Front Camera** | OV3660 / ESP32-CAM model | Mounted on mast (`0.0785, 0, 0.055`), $640\times480$ @ $30\text{ Hz}$ downscaled to $320\times240$ |
| **Ultrasonic Sensor** | HC-SR04 model | Mounted at front (`0.1305, 0, 0.04`), $15^\circ$ FOV, $0.02\text{–}4.0\text{ m}$ range |
| **IMU** | 6-axis / 9-axis orientation & yaw rate | Provides `/imu` orientation and angular velocity $\omega_z$ |

---

## 2. System Architecture

The software architecture follows a decoupled **Sense → Estimate → Decide → Control → Actuate** ROS 2 node graph:

- **Bridge & Sensor Conversion:** `ros_gz_bridge` translates Gazebo transport topics into ROS 2 messages. `ultrasonic_converter.py` converts Gazebo's narrow-cone `LaserScan` (`/ultrasonic/scan`) into standard `sensor_msgs/Range` (`/ultrasonic/front`).
- **Perception:** `esp32_vision_node.py` processes front camera images into lateral and heading lane errors; `obstacle_detection.py` filters ultrasonic range measurements with hysteresis; `environment_representation.py` aggregates semantic lane/obstacle state for RViz2 visualization.
- **State Estimation:** `localization.py` fuses `/odom` and `/imu` into `/odometry/filtered`, `/robot_pose`, `/localization/path`, and the `odom → base_link` TF transform.
- **Planning & Control:** `decision_making.py` manages the Task 2 finite state machine (FSM); `controller_task1.py` and `controller_task2.py` generate velocity commands on `/cmd_vel_controller`.
- **Actuation & Safety:** `robot_driver.py` enforces kinematic feasibility, acceleration slew-rate limits, emergency stop, and a deadman watchdog before publishing `/cmd_vel` and `/wheel_cmd`.

---

## 3. Mathematical Modeling

### 3.1 Differential-Drive Kinematics (`robot_driver.py`)
Let $v$ be the linear velocity of the drive axle, $\omega$ the chassis angular velocity, $L = 0.248\text{ m}$ the wheel separation, and $r = 0.0325\text{ m}$ the wheel radius.

**Forward Kinematics:**
$$v = \frac{r(\omega_R + \omega_L)}{2}, \qquad \omega = \frac{r(\omega_R - \omega_L)}{L}$$
$$\dot{x} = v\cos\theta, \qquad \dot{y} = v\sin\theta, \qquad \dot{\theta} = \omega$$

**Inverse Kinematics:**
$$\omega_L = \frac{v - \frac{L}{2}\omega}{r}, \qquad \omega_R = \frac{v + \frac{L}{2}\omega}{r}$$

To preserve turning curvature when a commanded turn exceeds physical motor limits ($\omega_{\max} = 21.0\text{ rad/s}$), `robot_driver.py` applies **proportional wheel saturation**:
$$\text{if } \max(|\omega_L|, |\omega_R|) > \omega_{\max}, \quad \text{scale } (\omega_L, \omega_R) \text{ by } \frac{\omega_{\max}}{\max(|\omega_L|, |\omega_R|)}$$
and recomputes $(v, \omega)$ via forward kinematics.

### 3.2 Axle-to-Base Frame Transformation (`complementary.py`)
Because the drive axle sits $d_{\text{axle}} = 0.0395\text{ m}$ behind `base_link`, the `base_link` pose $(x_{\text{base}}, y_{\text{base}}, \psi)$ is computed from the axle pose $(x_{\text{axle}}, y_{\text{axle}}, \psi)$ as:
$$x_{\text{base}} = x_{\text{axle}} + d_{\text{axle}}(\cos\psi - 1), \qquad y_{\text{base}} = y_{\text{axle}} + d_{\text{axle}}\sin\psi$$

---

## 4. Simulation Methodology

The simulation is built on **ROS 2 Jazzy** and **Gazebo Harmonic (`gz sim 8.11`)** with two dedicated SDF worlds:
- **`worlds/task1.sdf`:** Single straight $10\text{ m}$ lane ($40\text{ cm}$ wide, centered at $y = 0\text{ m}$) bounded by black electrical tape. Robot spawns at $x = 0.15\text{ m}$.
- **`worlds/task2.sdf`:** Dual straight $10\text{ m}$ lanes ($40\text{ cm}$ each: right lane centered at $y = -0.20\text{ m}$, left lane centered at $y = +0.20\text{ m}$), with Obstacle 1 in the right lane at $x = 4\text{ m}$ and Obstacle 2 in the left lane at $x = 8\text{ m}$.

**Realistic Hardware Fidelity:**
1. **Camera Degradation:** Raw $640\times480$ Gazebo images are resized to $320\times240$ and JPEG-compressed (`Q = 80`) inside `esp32_vision_node.py` to replicate the physical ESP32-CAM OV3660 RTSP/MJPEG stream.
2. **Motor & Drive Dynamics:** Gazebo wheel acceleration is limited (`+1.6` / `-2.5 m/s²`), and `robot_driver.py` enforces `max_linear_accel = 1.60 m/s²` and `max_angular_accel = 6.50 rad/s²`.
3. **Optional Sensor Noise (`noise:=true`):** `sensor_noise.py` injects realistic non-idealities without altering ground truth physics: `1024` ticks/rev encoder quantization, $\pm 0.1\%$ opposing wheel scale error, $0.2\%$ wheel scatter, $2\%$ periodic wheel slip over-read, $0.003\text{ rad}$ IMU yaw scatter, $0.005\text{ rad/s}$ gyro rate scatter, and $0.0005\text{ rad/s}$ integrated gyro bias.
4. **Automated Verification (`verify_simulation.sh` & `evaluate_sim.py`):** Headless end-to-end runs record MCAP rosbags, verify `base_link` stop position ($x \ge 10.0\text{ m}$, translation $< 2\text{ mm}$, yaw change $< 0.01\text{ rad}$), check localization RMSE against Gazebo truth, and audit every sampled pose for wheel-to-tape contact and obstacle clearance.

---

## 5. Perception Algorithms

### 5.1 Dual-Lookahead Camera Lane Detection (`esp32_vision_node.py`)
Building on the camera calibration and Inverse Perspective Mapping (IPM) concepts from the course vision labs, `esp32_vision_node.py` wraps the bundled `esp32_cam_vision` V1 detector and executes two parallel bird's-eye IPM pipelines per frame (~$17\text{–}18\text{ ms}$ combined processing time, ~$27\text{ Hz}$):

- **Near Detector (`config/sim_320x240_near.json`):** Covers $0.35\text{–}0.85\text{ m}$ ahead with a **$0.45\text{ m}$ lookahead**. Provides high spatial resolution for tight lateral centering and maintains valid lane tracking up to $x \approx 9.27\text{ m}$ before the $10\text{ m}$ tape ends.
- **Far Detector (`config/sim_320x240_far.json`):** Covers $0.35\text{–}1.70\text{ m}$ ahead with a **$1.20\text{ m}$ lookahead**. Captures all three lane boundaries simultaneously in Task 2 for unambiguous `left`/`right` lane verification (`dual_verified` mode) and low-noise heading estimation.

The node converts V1 positive-right outputs into ROS-standard positive-left `/lane_error` and `/heading_error`, publishes `/lane_detected`, `/vision/lane` (JSON diagnostics), and `/camera/processed` + `/camera/birdseye` debug feeds.

### 5.2 Hysteresis Obstacle Detection (`obstacle_detection.py`)
To prevent chattering at the detection boundary, `obstacle_detection.py` applies a **Schmitt-trigger hysteresis filter** to `/ultrasonic/front`:
- **Trigger (`obstacle_detected = True`):** When valid range $d \le 1.70\text{ m}$ (or sensor unhealthy/stale $> 0.5\text{ s}$).
- **Clear (`obstacle_detected = False`):** Only when $d \ge 1.90\text{ m}$ (`threshold + 0.20 m`).

---

## 6. State Estimation

State estimation is implemented in `localization.py` and `complementary.py` using **timestamp-aligned fixed-weight complementary fusion** of wheel odometry (`/odom`) and IMU heading (`/imu`), without access to Gazebo ground truth:

1. **Startup Heading Alignment (`StartupHeading`):** While stationary at launch, stationary IMU samples ($\lvert \omega_z \rvert \le 0.04\text{ rad/s}$) align the IMU frame to the initial wheel heading and optionally estimate stationary gyro bias (`integrated_heading` mode for noisy runs).
2. **Timestamp Matching & Gyro Propagation:** For each wheel odometry message at time $t$, the latest unused IMU sample at $t_i \le t$ (within $30\text{ ms}$) is propagated forward using gyro rate $\omega_z$:
   $$\psi_{\text{imu}}(t) = \psi_{\text{imu}}(t_i) + \omega_z (t - t_i)$$
3. **Complementary Heading Update:** Given wheel turn $\Delta \psi_{\text{odom}}$ and wheel weight $w = 0.15$ (85% IMU correction):
   $$\hat{\psi}_{\text{pred}} = \text{wrap}(\psi_{k-1} + \Delta\psi_{\text{odom}})$$
   $$\psi_k = \text{wrap}\!\left(\hat{\psi}_{\text{pred}} + (1 - w)\,\text{wrap}(\psi_{\text{imu,aligned}} - \hat{\psi}_{\text{pred}})\right)$$
4. **Midpoint Pose Integration:** Signed wheel travel $\Delta s$ is integrated at the midpoint of the old and new fused headings:
   $$x_k = x_{k-1} + \Delta s \cos\!\left(\psi_{k-1} + \tfrac{1}{2}\text{wrap}(\psi_k - \psi_{k-1})\right), \quad y_k = y_{k-1} + \Delta s \sin\!\left(\psi_{k-1} + \tfrac{1}{2}\text{wrap}(\psi_k - \psi_{k-1})\right)$$

---

## 7. Control Design & Decision Making

### 7.1 Task 2 Finite State Machine (`decision_making.py`)
`decision_making.py` runs at $50\text{ Hz}$ and coordinates lane switching using `/odometry/filtered` and `/obstacle_detected`:

```mermaid
stateDiagram-v2
    [*] --> WAITING
    WAITING --> FOLLOW_RIGHT : First valid pose received
    FOLLOW_RIGHT --> CHANGE_LEFT : obstacle_detected == True (Obs 1 at ~1.9 m progress)
    CHANGE_LEFT --> FOLLOW_LEFT : |y - y_target| <= 2.5 cm AND |heading_err| <= 0.10 rad AND dx >= 1.20 m
    FOLLOW_LEFT --> CHANGE_RIGHT : second_armed AND obstacle_detected == True (Obs 2 at ~5.95 m progress)
    CHANGE_RIGHT --> FOLLOW_RIGHT_FINAL : |y - y_target| <= 2.5 cm AND |heading_err| <= 0.10 rad AND dx >= 1.20 m
    FOLLOW_RIGHT_FINAL --> FINISHED : progress >= 9.89 m (TARGET_DISTANCE - 0.01)
    FOLLOW_RIGHT_FINAL --> FAULT : progress >= 9.90 m without FINISHED
```

### 7.2 Hybrid Motion Control (`controller_task1.py`, `controller_task2.py`)
- **Lane Following (PID + Heading + IMU Damping, 50 Hz):**  
  During `SINGLE` (Task 1) and `FOLLOW_RIGHT` / `FOLLOW_LEFT` / `FOLLOW_RIGHT_FINAL` (Task 2), the robot cruises at $v = 0.62\text{ m/s}$ with PID lateral control ($K_p = 2.8$, $K_i = 0.04$, $K_d = 0.20$) plus heading error feedback ($K_h = 2.6$) and IMU yaw-rate damping.
- **Direct Pure Pursuit for Lane Changes (Task 2):**  
  During `CHANGE_LEFT` and `CHANGE_RIGHT`, the robot slows to $0.52\text{ m/s}$ and steers directly toward a lookahead point on the target lane center using an **error-adaptive preview distance** ($0.65\text{ m}$ when $|dy| \ge 0.40\text{ m}$ for smooth entry, tightening linearly to $0.35\text{ m}$ near the target center). From the drive axle, for robot-frame lateral displacement $y_{\text{lat}} = dy\cos\psi - dx\sin\psi$ and chord squared $L_d^2 = dx^2 + dy^2$:
  $$\omega = \frac{2 v \, y_{\text{lat}}}{L_d^2}, \qquad |\omega| \le 1.40\text{ rad/s}$$
- **Final Approach:** Within $1.80\text{ m}$ of the finish in Task 2, Pure Pursuit tracks an exponentially smoothed lane center estimate ($0.85 / 0.15$) with a $0.75\text{ m}$ preview and smooth square-root braking ($\le 0.60\text{ m/s}$), holding the last valid vision estimate after the $10\text{ m}$ tape ends.

---

## 8. ROS 2 Implementation

The package `amr_description` (`ament_cmake` + Python scripts) is launched via `autonomous.launch.py` (or `run.sh`):

| Node | Script | Key Subscribed Topics | Key Published Topics |
| :--- | :--- | :--- | :--- |
| `esp32_vision_node` | `esp32_vision_node.py` | `/camera/image_raw`, `/target_lane`, `/navigation_state` | `/lane_error`, `/heading_error`, `/lane_detected`, `/vision/lane`, `/camera/processed`, `/camera/birdseye` |
| `ultrasonic_converter` | `ultrasonic_converter.py` | `/ultrasonic/scan` | `/ultrasonic/front` |
| `obstacle_detection` | `obstacle_detection.py` | `/ultrasonic/front` | `/obstacle_detected`, `/obstacle_distance`, `/obstacle_sensor_ok` |
| `localization` | `localization.py` | `/odom`, `/imu` | `/odometry/filtered`, `/robot_pose`, `/localization/path`, `/tf` |
| `environment_representation` | `environment_representation.py` | `/vision/lane`, `/obstacle_*`, `/odometry/filtered` | `/environment/markers`, `/environment/state` |
| `decision_making` | `decision_making.py` | `/odometry/filtered`, `/obstacle_detected`, `/obstacle_distance` | `/navigation_state`, `/target_lane`, `/target_lane_y`, `/lane_change_start_x`, `/emergency_stop` |
| `controller_task1` / `2` | `controller_task1.py` / `2.py` | `/odometry/filtered`, `/imu`, `/lane_error`, `/heading_error`, `/navigation_state` | `/cmd_vel_controller` |
| `robot_driver` | `robot_driver.py` | `/cmd_vel_controller`, `/emergency_stop` | `/cmd_vel`, `/wheel_cmd` |

---

## 9. Experimental Results

The following results are taken directly from the verified `pid_pursuit` closed-loop runs (`verification/pid_pursuit/*/report.json`) and the `final1`/`final2` series audit (`verification/results.json`):

### 9.1 Current Stack (`pid_pursuit`: Complementary Fusion + PID + Direct Pure Pursuit)

| Metric | Task 1 (Clean) | Task 2 (Clean) | Task 2 (Noisy) |
| :--- | :---: | :---: | :---: |
| **Finish Verified ($x \ge 10.0\text{ m}$)** | ✅ ($10.0498\text{ m}$) | ✅ ($10.0505\text{ m}$) | ✅ ($10.0406\text{ m}$) |
| **Ground-Truth Progress ($\Delta x$)** | $9.8998\text{ m}$ | $9.9005\text{ m}$ | $9.8906\text{ m}$ |
| **Execution Time** | **16.30 s** | **17.50 s** | **17.50 s** |
| **Outer / Middle Tape Touches** | **0** / N/A | **0** / **0** | **0** / **0** |
| **Minimum Outer Tape Margin** | $50.7\text{ mm}$ | $40.0\text{ mm}$ | $35.1\text{ mm}$ |
| **Obstacle Clearances (Obs 1 / Obs 2)** | N/A | $145.2\text{ mm}$ / $146.5\text{ mm}$ | $143.9\text{ mm}$ / $150.0\text{ mm}$ |
| **Localization Position RMSE** | $0.0074\text{ mm}$ | $0.279\text{ mm}$ | $8.71\text{ mm}$ |
| **Peak Localization Error** | $0.070\text{ mm}$ | $0.843\text{ mm}$ | $17.34\text{ mm}$ |
| **Vision Rate / Mean Proc Time** | $27.30\text{ Hz}$ / $16.76\text{ ms}$ | $26.64\text{ Hz}$ / $18.06\text{ ms}$ | $28.87\text{ Hz}$ / $17.13\text{ ms}$ |
| **Peak Wheel Command** | $19.08\text{ rad/s}$ ($182\text{ RPM}$) | $19.61\text{ rad/s}$ ($187\text{ RPM}$) | $19.65\text{ rad/s}$ ($188\text{ RPM}$) |

### 9.2 Task 2 State Transition Telemetry (`pid_pursuit/task2_clean/report.json`)
- `FOLLOW_RIGHT` ($0.0\text{ m}$) $\rightarrow$ `CHANGE_LEFT` at **$1.900\text{ m}$ progress** (Obs 1 detected at $1.696\text{ m}$ range)
- `CHANGE_LEFT` $\rightarrow$ `FOLLOW_LEFT` at **$3.105\text{ m}$ progress** ($y = +0.2038\text{ m}$)
- `FOLLOW_LEFT` $\rightarrow$ `CHANGE_RIGHT` at **$5.951\text{ m}$ progress** (Obs 2 detected at $1.674\text{ m}$ range)
- `CHANGE_RIGHT` $\rightarrow$ `FOLLOW_RIGHT_FINAL` at **$7.145\text{ m}$ progress** ($y = -0.2033\text{ m}$)
- `FOLLOW_RIGHT_FINAL` $\rightarrow$ `FINISHED` at **$9.892\text{ m}$ progress** ($y = -0.1973\text{ m}$)

---

## 10. Performance Analysis

1. **Lane-Keeping & Obstacle Clearance:** Across all clean and noisy trials, the robot maintained **zero tape touches** with a minimum outer tape margin of $35.1\text{–}50.7\text{ mm}$ and obstacle clearances exceeding $143\text{ mm}$. Task 1 lateral deviation stayed within $1.3\text{ mm}$ (`max_abs_lat_task1_gt_m = 0.0013 m`).
2. **Vision Robustness:** Even under $320\times240$ JPEG compression, `esp32_vision_node.py` achieved **100% valid dual-verified detection** in `FOLLOW_RIGHT`, **98.4%–99.3%** in `FOLLOW_LEFT`, and **74.4%–76.0%** in `FOLLOW_RIGHT_FINAL` (where the tape ends near the finish and the controller smoothly holds the last valid estimate).
3. **Localization Accuracy & Noise Resilience:** Incorporating the $39.5\text{ mm}$ axle-to-base offset and timestamp-aligned IMU heading fusion kept clean position RMSE below $0.3\text{ mm}$. Under injected encoder quantization, scale error, wheel slip, and gyro drift (`noise:=true`), position RMSE remained $8.71\text{ mm}$ with zero tape violations.
4. **Actuator Feasibility:** Peak commanded wheel speeds ($19.08\text{–}19.65\text{ rad/s}$) remained comfortably below the $21.0\text{ rad/s}$ ($200\text{ RPM}$) software cap and $21.99\text{ rad/s}$ ($210\text{ RPM}$) motor limit.

---

## 11. Discussion and Conclusions

The developed ROS 2 Jazzy + Gazebo Harmonic simulation stack satisfies all MCT443s project requirements for both Task 1 and Task 2. Key engineering takeaways include:

- **Dual-Lookahead IPM Vision** bridges the trade-off between near-field lateral precision and far-field multi-lane disambiguation, while directly matching the physical ESP32-CAM OV3660 resolution and compression profile.
- **Hybrid PID + Direct Pure Pursuit Control** provides tight straight-line tracking alongside smooth, tunable lane-change trajectories without requiring complex polynomial replanning.
- **Hardware-Ready Architecture:** Because `esp32_vision_node.py` already supports `source:=http` for live MJPEG streams and `robot_driver.py` isolates `/cmd_vel` actuation behind a clean kinematic & watchdog layer, transitioning from Gazebo to physical hardware requires minimal changes.

**Limitations & Future Work:**  
- Complementary fusion relies on wheel odometry for longitudinal distance and cannot independently reject sustained longitudinal wheel slip without an external longitudinal reference.
- Physical deployment requires running the OV3660 checkerboard lens and ground-plane calibration workflow (`tools/CAMERA.md`) prior to closed-loop hardware trials.
