#!/bin/bash
# Install the DRT2-13 autostart on the IPC. Run on the IPC as: sudo deploy/ipc/install.sh
# Undo: sudo systemctl disable --now dexmart-robot dexmart-can
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"
# The files name the AAEON IPC account (aaeon, uid 1000); install for the account that ran sudo instead.
U="${SUDO_USER:-aaeon}"
UID_U="$(id -u "$U")"
for_user() { sed -e "s/aaeon/$U/g" -e "s|/1000\b|/$UID_U|g" -e "s/@1000\./@$UID_U./g" "$1"; }
install -d -m 0755 /etc/dexmart
[ -f /etc/dexmart/robot.env ] || for_user "$HERE/robot.env" | install -m 0644 /dev/stdin /etc/dexmart/robot.env   # never overwrite edits
rm -f /etc/udev/rules.d/80-dexmart-can.rules   # names are set by dexmart-can-setup from bus traffic; older installs bound them by serial
[ -f "/lib/modules/$(uname -r)/updates/gs_usb.ko" ] || echo "WARNING: gs_usb.ko missing; see docs/ipc_environment.md"
install -m 0755 -o root -g root "$HERE/can_setup.sh" /usr/local/sbin/dexmart-can-setup   # re-run after a change
install -m 0644 "$HERE/dexmart-can.service" /etc/systemd/system/
for_user "$HERE/dexmart-robot.service" | install -m 0644 /dev/stdin /etc/systemd/system/dexmart-robot.service
loginctl enable-linger "$U"
systemctl daemon-reload
systemctl enable dexmart-can.service dexmart-robot.service
echo "Installed. Check /etc/dexmart/robot.env, then: sudo systemctl start dexmart-can dexmart-robot"
