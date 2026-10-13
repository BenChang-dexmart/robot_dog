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
systemctl disable --now dexmart-usb2can.service 2>/dev/null || true   # older single-bridge unit: it would share the tty with the new bridge
rm -f /etc/systemd/system/dexmart-usb2can.service   # older single-bridge unit, replaced by the dexmart-usb2can@ template (stopped just above)
[ -f "/lib/modules/$(uname -r)/updates/gs_usb.ko" ] || echo "NOTE: gs_usb.ko missing; needed only for gs_usb (candleLight) adapters such as the IMU adapter. The bundle installer (deploy/bundle/install.sh, step 5/7) builds and installs it when gs_usb is not already present."
install -m 0755 -o root -g root "$HERE/can_setup.sh" /usr/local/sbin/dexmart-can-setup   # re-run after a change
install -m 0644 "$HERE/dexmart-can.service" /etc/systemd/system/
for_user "$HERE/dexmart-robot.service" | install -m 0644 /dev/stdin /etc/systemd/system/dexmart-robot.service
for_user "$HERE/dexmart-usb2can@.service" | install -m 0644 /dev/stdin /etc/systemd/system/dexmart-usb2can@.service   # template: udev starts the instances, never enabled
install -m 0644 "$HERE/81-dexmart-usb2can.rules" /etc/udev/rules.d/81-dexmart-usb2can.rules
usermod -aG dialout "$U"   # serial access for the USB2CAN ports (takes effect at the next login)
loginctl enable-linger "$U"
systemctl daemon-reload
udevadm control --reload
udevadm trigger --subsystem-match=tty   # udev starts dexmart-usb2can@N only on a later plug-in or boot; the explicit start below covers an adapter already plugged in: TX enabled from this moment
udevadm settle --timeout=5 || true
for N in 0 1; do [ -e "/dev/dexmart_usb2can$N" ] && systemctl start --no-block "dexmart-usb2can@$N.service" || true; done
systemctl enable dexmart-can.service dexmart-robot.service
echo "Installed. Check /etc/dexmart/robot.env, then: sudo systemctl start dexmart-can dexmart-robot. A USB2CAN bridge that was already running keeps the OLD code until reboot; or, with dexmart-robot stopped and no motor holding a load, run: sudo systemctl restart 'dexmart-usb2can@*'"
