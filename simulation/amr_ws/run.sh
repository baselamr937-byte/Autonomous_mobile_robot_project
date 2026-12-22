#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
TASK="${1:-task1}"
VISION="${2:-esp32}"
VIEWER="${3:-none}"
case "$TASK" in task1|task2) ;; *) echo "Usage: bash run.sh [task1|task2] [esp32|legacy] [none|rviz|rqt|both]" >&2; exit 2;; esac
case "$VISION" in esp32|legacy) ;; *) echo "Usage: bash run.sh [task1|task2] [esp32|legacy] [none|rviz|rqt|both]" >&2; exit 2;; esac
case "$VIEWER" in none|rviz|rqt|both) ;; *) echo "Usage: bash run.sh [task1|task2] [esp32|legacy] [none|rviz|rqt|both]" >&2; exit 2;; esac
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export GZ_SIM_RESOURCE_PATH="$PWD/install/amr_description/share${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export ROS_DOMAIN_ID=168 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_PARTITION=amr_sim_$$
exec ros2 launch amr_description autonomous.launch.py task:="$TASK" vision:="$VISION" viewer:="$VIEWER"
