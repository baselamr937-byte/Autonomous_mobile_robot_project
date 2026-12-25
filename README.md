# MCT443s Design of Autonomous Systems — Autonomous Mobile Robot (AMR)

**Ain Shams University — Faculty of Engineering (Mechatronics Engineering)**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-FF6B00?logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![MATLAB / Simulink](https://img.shields.io/badge/MATLAB%20%2F%20Simulink-Bonus%20Models-0076A8)](Matlab/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Complete **ROS 2 Jazzy + Gazebo Harmonic** simulation stack, **MATLAB/Simulink** multibody & control models, **ESP32-CAM (OV3660)** dual-lookahead IPM vision, complementary wheel-IMU localization, hybrid PID & Pure Pursuit motion control, physical hardware design, and automated verification suite for the **MCT443s Autonomous Mobile Robot** course project.

---

## Key Capabilities & Verified Results

| Benchmark / Metric | Task 1 (Clean) | Task 2 (Clean) | Task 2 (Noisy) |
| :--- | :---: | :---: | :---: |
| **Execution Time** | **16.30 s** | **17.50 s** | **17.50 s** |
| **Outer / Middle Tape Touches** | **0** / N/A | **0** / **0** | **0** / **0** |
| **Minimum Tape Clearance** | `50.7 mm` | `40.0 mm` | `35.1 mm` |
| **Obstacle Clearances (Obs 1 / Obs 2)** | N/A | `145.2 mm` / `146.5 mm` | `143.9 mm` / `150.0 mm` |
| **Localization Position RMSE** | `0.0074 mm` | `0.279 mm` | `8.71 mm` *(vs. `146.18 mm` raw `/odom`)* |
| **Hardware Track Best Time** | **32 s** *(0 touches)* | **41 s** *(0 touches)* | — |

---

## Autonomous Software Pipeline

![MCT443s AMR End-to-End Pipeline](docs/images/pipeline_architecture.png)

## Project Tasks (Task 1 & Task 2)

![Task 1 and Task 2 Track Illustration](docs/images/tasks_illustration.png)

### Dual-Lookahead Vision & Task 2 FSM

![Dual-Lookahead Vision and Task 2 FSM](docs/images/vision_fsm_diagram.png)

### Closed-Loop Telemetry & Disturbance Rejection

| Recorded Task 2 Telemetry | Clean vs. Noisy Localization |
| :---: | :---: |
| ![Task 2 Telemetry](docs/images/telemetry_task2_clean.png) | ![Localization Clean vs Noisy](docs/images/localization_clean_vs_noisy.png) |

---

## Hardware Platform & Custom PCB

- **Chassis:** Differential-drive AMR (`27.6 cm` width, `L = 0.248 m`, `r = 0.0325 m`) designed in SolidWorks ([hardware/design.jpg](hardware/design.jpg), [hardware/design_1.jpg](hardware/design_1.jpg)).
- **Compute & Actuation:** ESP32 + L298N motor driver + 2× GA25-370 DC geared motors with encoders (`210 RPM`), custom `64.26 × 92.71 mm` carrier PCB ([hardware/pcb.jpg](hardware/pcb.jpg)), and full wiring schematic ([hardware/wiring_diagram.jpg](hardware/wiring_diagram.jpg)).
- **Sensors:** ESP32-CAM (`OV3660`) with ground-plane IPM calibration ([hardware/calibration_camera.jpg](hardware/calibration_camera.jpg)), `MPU6050` 6-axis IMU, and `HC-SR04` ultrasonic sensor.

---

## Repository Structure

```text
.
├── README.md                                                   # Project overview, pipeline & quick start
├── LICENSE
├── docs/                                                       # Technical report, diagrams & specification
│   ├── images/                                                 # High-res pipeline, task, FSM & telemetry plots
│   ├── MCT443s_AMR_Technical_Report.docx                       # Full technical report (Sec. 9.1 & 9.2)
│   ├── TECHNICAL_REPORT.md                                     # Markdown technical summary
│   └── MCT443s Design of Autonomous Systems Project v1.0.pdf   # Course project specification
├── hardware/                                                   # CAD renders, custom PCB, wiring & camera calibration
│   ├── design.jpg / design_1.jpg                               # SolidWorks CAD assembly views
│   ├── pcb.jpg                                                 # Custom carrier/breakout PCB layout
│   ├── wiring_diagram.jpg                                      # Complete electrical wiring & pinout
│   ├── calibration_camera.jpg                                  # Real-world OV3660 IPM track calibration
│   └── camera calibration.pdf                                  # Printable OV3660 9x6 (18 mm) checkerboard
├── Matlab/                                                     # Optional MATLAB / Simulink & Simscape models
│   ├── AMR_Centerline_project/                                 # Simulink centerline + Stateflow + Simscape 3D CAD
│   └── AMR_Pure_Pursuit/                                       # Simulink Pure Pursuit model
└── simulation/
    └── amr_ws/                                                 # ROS 2 Jazzy workspace
        ├── README.md                                           # Detailed simulation & verification guide
        ├── run.sh                                              # One-command GUI launcher (Gazebo + RViz2 / RQT)
        ├── verify_simulation.sh                                # Headless end-to-end verification & tape-touch audit
        ├── verify_series.sh                                    # Multi-trial verification runner
        ├── tools/                                              # Evaluation, replay, calibration & unit tests
        ├── verification/                                       # Verified runs (pid_pursuit, final1, final2), RViz & rqt_graph
        └── src/amr_description/                                # ROS 2 package (URDF, meshes, worlds, launch, scripts)
```

---

## Quick Start (ROS 2 Jazzy + Gazebo Harmonic)

```bash
cd simulation/amr_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_description
source install/local_setup.bash

# Launch Task 2 (Obstacle Avoidance + Lane Switching) with RViz2
bash run.sh task2 esp32 rviz

# Or run headless automated verification (clean or noisy)
bash verify_simulation.sh task2 esp32 186 clean "$PWD/verification/my_run/bag"
bash verify_simulation.sh task2 esp32 186 noisy "$PWD/verification/my_noisy_run/bag"
```

For full architecture details, sensor noise models, and experimental results, see [simulation/amr_ws/README.md](simulation/amr_ws/README.md) and [docs/TECHNICAL_REPORT.md](docs/TECHNICAL_REPORT.md).

---

## Team — Ain Shams University (Mechatronics)

| # | Name | ID | Contribution Areas |
| :---: | :--- | :---: | :--- |
| 1 | Mahmoud Hesham Mohamed | `2100605` | Mechanical design (30% CAD), electrical wiring, power distribution |
| 2 | Ziad Shady Mohieeldien | `2100305` | ROS 2 & Gazebo simulation, machine vision, MATLAB bonus tasks, system integration |
| 3 | Basel Amr Ahmed Mokhtar | `2200207` | Sensor fusion, localization, technical documentation |
| 4 | Ahmed Hesham Zabilah | `2201439` | Wiring diagram, mathematical modeling, differential-drive kinematics |
| 5 | Elyas Fuad Zabilah | `2201438` | Obstacle avoidance, decision-making, component research & selection |
| 6 | Yousef Shaban Hassan | `2200455` | Mechanical design (70% CAD), mechanical assembly, PCB design, ROS 2 architecture |
| 7 | Ziad Omar Ahmed | `2200533` | Battery sizing, power consumption, voltage requirements |
| 8 | Ahmed Yousry Mohamed | `2002051` | Dashboard, hardware testing, video |
