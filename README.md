# MCT443s Design of Autonomous Systems — Autonomous Mobile Robot (AMR)

**Ain Shams University — Faculty of Engineering (Mechatronics Engineering)**

Complete ROS 2 Jazzy + Gazebo Harmonic simulation stack, perception, complementary localization, hybrid motion control, verification suite, CAD renders, and technical documentation for the **MCT443s Autonomous Mobile Robot** course project.

## Autonomous Software Pipeline

![MCT443s AMR End-to-End Pipeline](docs/images/pipeline_architecture.png)

## Project Tasks (Task 1 & Task 2)

![Task 1 and Task 2 Track Illustration](docs/images/tasks_illustration.png)

### Dual-Lookahead Vision & Task 2 FSM

![Dual-Lookahead Vision and Task 2 FSM](docs/images/vision_fsm_diagram.png)

## Repository Structure

```text
.
├── README.md                                                   # Project overview, pipeline & quick start
├── LICENSE
├── docs/                                                       # Project documentation, diagrams & reports
│   ├── images/                                                 # High-res pipeline, task & FSM diagrams
│   ├── MCT443s_AMR_Technical_Report.docx                       # Full editable technical report (Sec. 9.1 & 9.2)
│   ├── TECHNICAL_REPORT.md                                     # Markdown technical summary
│   └── MCT443s Design of Autonomous Systems Project v1.0.pdf   # Course project specification
├── hardware/                                                   # CAD renders & physical calibration
│   ├── design.jpg                                              # SolidWorks CAD assembly (front-top view)
│   ├── design_1.jpg                                            # SolidWorks CAD assembly (side view)
│   └── camera calibration.pdf                                  # Printable OV3660 9x6 (18 mm) calibration board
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
