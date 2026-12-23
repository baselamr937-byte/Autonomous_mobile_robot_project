# MCT443s AMR Technical Documentation

This directory contains all documentation for the Autonomous Mobile Robot (AMR) project including:
- Technical reports
- MATLAB simulations 
- System architecture diagrams
- Implementation details

## Documentation Structure

### Technical Reports
- `TECHNICAL_REPORT.md` - Main technical report document
- `MCT443s_AMR_Technical_Report.docx` - Final formatted report
- `MCT443s_AMR_Technical_Report_updated.docx` - Updated version

### MATLAB Simulations
- `Matlab/AMR_Centerline_project/` - Centerline tracking simulations
- `Matlab/AMR_Pure_Pursuit/` - Pure pursuit algorithm simulations  
- `Matlab/Matlab Bouns.mkv` - Video demonstration
- `Matlab/Matlab Bouns.mp4` - Video demonstration

### System Architecture
- `images/` - Diagrams and figures used in documentation
- `MCT443s Design of Autonomous Systems Project v1.0.pdf` - Course project specification

## Project Overview

The AMR project consists of:
1. Simulation environment (ROS 2 Jazzy + Gazebo Harmonic)
2. Perception system (dual-lookahead vision)
3. Localization system (wheel + IMU fusion)
4. Motion control system (PID + Pure Pursuit)
5. Decision making system (task 2 finite state machine)

## Key Features

- Task 1: Lane following with PID control
- Task 2: Obstacle avoidance with lane switching
- Real-time simulation with 50 Hz control loop
- Complete verification with ground-truth audit
- MATLAB simulations for algorithm validation