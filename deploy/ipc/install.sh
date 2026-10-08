#!/bin/bash
# Install the DRT2-13 autostart on the IPC. Run on the IPC as: sudo deploy/ipc/install.sh
# Undo: sudo systemctl disable --now dexmart-robot dexmart-can
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
install -d -m 0755 /etc/dexmart
[ -f /etc/dexmart/robot.env ] || install -m 0644 "$HERE/robot.env" /etc/dexmart/robot.env   # never overwrite edits
install -m 0644 "$HERE/80-dexmart-can.rules" /etc/udev/rules.d/80-dexmart-can.rules   # names by adapter serial
[ -f "/lib/modules/$(uname -r)/updates/gs_usb.ko" ] || echo "WARNING: gs_usb.ko missing; see docs/ipc_environment.md"
install -m 0755 -o root -g root "$HERE/can_setup.sh" /usr/local/sbin/dexmart-can-setup   # re-run after a change
install -m 0644 "$HERE/dexmart-can.service" "$HERE/dexmart-robot.service" /etc/systemd/system/
loginctl enable-linger aaeon
systemctl daemon-reload
systemctl enable dexmart-can.service dexmart-robot.service
echo "Installed. Check /etc/dexmart/robot.env, then: sudo systemctl start dexmart-can dexmart-robot"
