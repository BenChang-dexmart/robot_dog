#!/bin/bash
# Start the operator GUI on the PC as a client of the driver that runs on the IPC (same network).
# Usage: deploy/pc/dexmart_gui.sh [ros_domain_id=78] [--mock]      --mock: simulated robot, no ROS, no network
# The GUI opens no CAN socket. ROS 2 finds the IPC by itself when both use the same ROS_DOMAIN_ID
# (IPC: /etc/dexmart/robot.env) and sit on the same subnet; SSH plays no part in this.
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
export ROS_LOCALHOST_ONLY=0 DEXMART_DISCOVERY_RANGE=SUBNET   # hmi_clean.sh alone stays on this machine only
# WSL2 (WSLg): the X11 platform is the one observed working on 2026-10-11; Qt would pick Wayland by itself
grep -qi microsoft /proc/version 2>/dev/null && export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"
exec "$ROOT/docs/checklists/hmi_clean.sh" "$@"
