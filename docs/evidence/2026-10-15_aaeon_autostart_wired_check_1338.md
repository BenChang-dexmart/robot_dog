# 2026-10-15 ~13:38-13:55 CST — AAEON BOXER-8652AI-B1 autostart and environment re-check over a direct cable (hardware)

Purpose: operator asked for a re-check of DRT2-12, DRT2-13 and DRT2-14 before the 2026-10-16 acceptance; the operator's
main goal was DRT2-13 (boot autostart). DRT2-12 was then dropped by the operator ("2-12沒關係").

## Conditions

- IPC in delivery state, powered on by the operator at about 13:38 (laptop clock; IPC uptime 110 s at 13:39:50). The
  IPC clock reads 09:3x because it has no RTC and no network time; times below are laptop time or IPC uptime.
- Laptop `enp3s0f1` ↔ IPC `ether0` direct cable, IPv6 link-local `fe80::f657:b011:3e86:4359`. The operator ran
  `sudo sysctl -w net.ipv6.conf.enp3s0f1.disable_ipv6=0` and `ssh-copy-id` in their own terminal (the laptop key was
  re-added to `~/.ssh/authorized_keys` for this check). The IPC went silent on the cable a few minutes after each
  link-up, as on the 12:05 check; a re-plug (and the sysctl again) brought it back.
- The operator stated that no motor was holding a load.
- Claude ran one detached script on the IPC (`~/dexmart_check.sh`, copy kept in
  `scratch/aaeon_check_20261015_eve/`): read-only commands, then the DRT2-12 sync check
  (`docs/checklists/drt2_12_sync_check.py`, 30 s) after one `/motor/safe_feedback_poll` request, gated on
  `/diagnostics` showing `tx_policy FD_ONLY` and `armed_ids none`. No service restart, no config edit.
- The external Genesys USB hub was not seen by the IPC in this boot (`lsusb` shows only the internal Realtek/Microchip
  hubs and an FTDI bridge, no `05e3:*`), so neither USB2CAN board nor the Wi-Fi adapter was present.

## DRT2-13 boot autostart (IPC uptime ~150 s)

- `dexmart-robot`: enabled, active (running), NRestarts 0. `dexmart-can`: enabled, active (exited), NRestarts 0.
- `dexmart-usb2can@0`, `@1`: inactive (dead), NRestarts 0 — expected, they start from udev when a board appears;
  `/dev/dexmart_usb2can*` absent.
- Journal: `dexmart-robot: no network address after 120 s, starting anyway (...)`, then
  `Motor driver ready: backend=socketcan, interface=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, slots=12, control_rate=50 Hz`
  and `HI14 driver ready: backend=socketcan, interface=can0, node_id=8, frame_id=imu_link; receive-only`.
- `ros2 node list`: `/dexmart_hi14_imu_driver`, `/dexmart_motor_driver`.
- `ros2 topic list -t`: `/diagnostics`, `/imu/data`, `/imu/euler`, `/joint_states`, `/motor_commands`, `/motor_status`,
  `/parameter_events`, `/rosout` (8).
- `ros2 topic hz`: `/imu/data` 49.474 / 49.744 Hz; `/motor_status` 49.963 / 49.981 Hz; `/joint_states` no messages
  (no motor bus).
- `can0` UP. `/diagnostics`: `tx_policy FD_ONLY`, `armed_ids none`.

Result: after power-on both drivers start by themselves and every topic is listed. The motor side could not be
exercised because the USB hub was absent. This was one cold boot; it is not a repeated cold-boot test.

## DRT2-14 environment, compared with `docs/manual/ENVIRONMENT_zh-TW.md`

- `/proc/product` `BOXER-8652AI-B1_J6.2.1_A00_1.0.0_20260205`; `/etc/nv_tegra_release` R36 REVISION 4.4;
  `Ubuntu 22.04.5 LTS`; kernel `5.15.148-tegra`; `Python 3.10.12`; `ROS_DISTRO=humble`, `RMW_IMPLEMENTATION` unset
  (Fast DDS default); `ros-humble-ros-base 0.10.0-1jammy.20260916.125240`,
  `ros-humble-rmw-fastrtps-cpp 6.2.10-1jammy.20260907.212405`; 191 `ros-humble-*` packages, 2370 dpkg `ii` total.
  All match section 6.
- `pip list --user`: exceptiongroup 1.3.1, gs-usb 0.3.1, packaging 26.3, pluggy 1.6.0, pytest 8.4.2, python-can 4.6.1,
  pyusb 1.3.1, tomli 2.4.1, typing_extensions 4.16.0.
- Extra modules in `/lib/modules/5.15.148-tegra/updates/` besides the L4T ones: `gs_usb.ko`, `mt76/` (6 modules) and
  **`rtl8xxxu.ko`**; `/etc/modules-load.d/` holds `gs_usb.conf`, `modules.conf`, `nv.conf`, **`rtl8xxxu.conf`**;
  loaded: `rtl8xxxu`, `gs_usb`. Section 6 lists only `mt76/` and `gs_usb.ko` (discrepancy: the spare TL-WN823N
  driver is installed and loaded at boot but not documented there).
- `/etc/dexmart/robot.env` (non-comment lines): identical to the section 1 table.
- Section 7 files present: the three `dexmart-*.service` units (10-14 15:34), `81-dexmart-usb2can.rules` (10-13),
  `/usr/local/sbin/dexmart-can-setup`, `~/robot_dog/deploy/ipc/start_robot.sh`, `~/robot_dog/config/motors.json`.
- `~/robot_dog/INSTALL_REPORT.txt`: all `ok`, `RESULT: PASS`.

## DRT2-12 (not measured)

- `/motor/safe_feedback_poll` enable returned `success=False, message='safe polling not started on all buses:
  SocketCAN motor bus is not transmit-ready'` (no USB2CAN boards), so no FD was sent. The sync check then reported
  `/imu/data` 50.0 Hz, stamp lag p95 3.628 ms, and no `/joint_states` → `result FAIL` (`both_topics_present false`).
  This is a missing motor bus, not a timestamp result. Poll disable returned `success=True`.
- A second detached script (`~/dexmart_drt2_12.sh`) was started to wait for the boards; the operator then dropped
  DRT2-12 and it was stopped (see Cleanup).

## Cleanup

See the section appended below once the IPC answered again.
