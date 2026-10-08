#!/bin/bash
# Start the ROS GUI with the snap/GTK session variables removed.
# Why: on this machine the desktop session exports VS Code snap paths (GTK_PATH, GIO_MODULE_DIR, XDG_DATA_DIRS...),
# and QApplication then dies with "symbol lookup error: /snap/core20/.../libpthread.so.0" (exit 127).
# Usage: docs/checklists/ros_gui_clean.sh [ros_domain_id=78]
# Sends nothing by itself; it only starts the GUI client of an already running driver in the same domain.
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT" || exit 1
set +u
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=${1:-78} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1} ROS_AUTOMATIC_DISCOVERY_RANGE=${DEXMART_DISCOVERY_RANGE:-LOCALHOST}   # Humble reads the first, Lyrical only the second (its setup.bash sets SUBNET)
exec env -u GTK_PATH -u GTK_EXE_PREFIX -u GIO_MODULE_DIR -u LOCPATH -u GTK_IM_MODULE_FILE \
    -u GSETTINGS_SCHEMA_DIR -u XDG_DATA_DIRS -u GTK_MODULES \
    ros2 run can_control dexmart_ros_gui
