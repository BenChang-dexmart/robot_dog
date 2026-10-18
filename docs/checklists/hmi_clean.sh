#!/bin/bash
# Start the new operator HMI (can_control/hmi, GUI phase 2) with the snap/GTK session variables removed
# (QApplication dies with a snap libpthread symbol error otherwise when started from a snap terminal).
# Usage: docs/checklists/hmi_clean.sh [ros_domain_id=78] [--ros|--mock] [--allow-pose-ros]
#   --ros  (default) client of an already running driver in the same domain
#   --mock simulated driver inside the GUI, no ROS, nothing reaches CAN
#   --allow-pose-ros  (with --ros) open pose mode under ROS; default closed (not verified on hardware)
# Starts no driver and opens no CAN socket. In --ros mode it sends /motor/enable, /motor/set_command and
# /motor/e_stop only after explicit operator actions (live mode, 1 s hold confirm); the driver's
# motor_tx_policy decides what reaches the bus.
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 1
set +u
for d in lyrical jazzy humble; do [ -f /opt/ros/$d/setup.bash ] && { source /opt/ros/$d/setup.bash; break; }; done   # bench / IPC
source ros2_ws/install/setup.bash
case "$1" in --*) set -- 78 "$@" ;; esac   # "hmi_clean.sh --mock" alone: default domain
[ $# -ge 2 ] || set -- "$1" --ros
export ROS_DOMAIN_ID=${1:-78} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1} ROS_AUTOMATIC_DISCOVERY_RANGE=${DEXMART_DISCOVERY_RANGE:-LOCALHOST}   # Humble reads the first, Lyrical only the second (its setup.bash sets SUBNET)
exec env -u GTK_PATH -u GTK_EXE_PREFIX -u GIO_MODULE_DIR -u LOCPATH -u GTK_IM_MODULE_FILE \
    -u GSETTINGS_SCHEMA_DIR -u XDG_DATA_DIRS -u GTK_MODULES \
    /usr/bin/python3 -m can_control.hmi.app "${@:2}"
