# 2026-10-15 ~11:58-12:13 CST — AAEON BOXER-8652AI-B1 re-check over a direct cable (hardware)

## Conditions

- The IPC is in delivery state (no NetworkManager Wi-Fi profiles, no sudoers file; IPC clock reads 1970 because it has
  no RTC and no network time). The operator connected the laptop `enp3s0f1` to the IPC `ether0` with a cable.
- The IPC asks for DHCP on `ether0` and gets nothing, so it has only IPv6 link-local `fe80::f657:b011:3e86:4359`
  (seen passively with tcpdump on the laptop). About 3-4 min after `ether0` comes up the IPC goes silent on the cable
  (carrier stays up); a cable re-plug brings it back. Cause UNKNOWN (hypothesis: NetworkManager gives up the DHCP
  activation and drops the link-local address).
- Operator, in their own terminal: `sudo sysctl -w net.ipv6.conf.enp3s0f1.disable_ipv6=0` on the laptop (the laptop's
  NetworkManager profile turns IPv6 off again on every re-plug) and `ssh-copy-id` to `aaeon@fe80::...%enp3s0f1`,
  so this check temporarily re-added the laptop key to `~/.ssh/authorized_keys`.
- Claude: read-only commands over SSH; one detached script on the IPC (`~/dexmart_check.sh`) for the ROS checks and
  one FD-only discovery, run only after `/diagnostics` showed `tx_policy FD_ONLY` and `armed_ids none`.
  No service restart, no config edit.

## Boot 1 (IPC uptime 166-230 s)

- `dexmart-robot`, `dexmart-can`, `dexmart-usb2can@0`, `dexmart-usb2can@1`: active, NRestarts 0.
- Both USB2CAN boards present at boot this time: `/dev/dexmart_usb2can0` -> ttyACM1 serial `394F354B3035` (front),
  `/dev/dexmart_usb2can1` -> ttyACM0 serial `397E354C3035` (rear). `can0` UP, 500 kbit/s.
- Driver journal: `dexmart-robot: no network address after 120 s, starting anyway (other computers will not see the
  nodes until: sudo systemctl restart dexmart-robot)`, then HI14 driver ready and `Motor driver ready: backend=socketcan,
  interface=FR=vcan01,FL=vcan02,RL=vcan11,RR=vcan12, slots=12, control_rate=50 Hz`.
- `/etc/dexmart/robot.env`: `MOTOR_TX_POLICY=FD_ONLY`, `ROS_DOMAIN_ID=78`, buses as above.
- Install report: `RESULT: PASS`, `version: 7b14341-20261014`.
- md5 of the 181 shipped files, taken from `git archive 7b14341` of the shipped paths: `md5sum -c --quiet` exit 0.
- Home: no `.bash_history`; `.ros/log` 20K; `/etc/sudoers.d/` holds only `README`; `~/.ssh/authorized_keys` present
  (re-added for this check). NetworkManager connections: `Wired connection 1` (ether0), `Wired connection 2`,
  `Default` (gsm), `docker0`.

## After a cable re-plug (IPC uptime 644-690 s), detached script output

```
## nodes
/dexmart_hi14_imu_driver
/dexmart_motor_driver
## /motor_status
average rate: 49.943
## /imu/data
average rate: 49.506
linear_acceleration:
  x: 0.1569064
  y: -0.12748645
  z: 9.79684335
## diagnostics
  - key: tx_policy
    value: FD_ONLY
  - key: fd_pending_ids
    value: none
  - key: armed_ids
    value: none
  - key: transmit_ready
    value: 'true'
  - key: rejected_commands
    value: '0'
## discover 664.53 s
## candump: 70 frames; non-FD frames below
(0000000688.504750) vcan12 011#017F627FF8181E1F
(0000000688.586500) vcan12 012#027CA07FF8201D1E
(0000000688.665626) vcan12 013#032DB07FF8041D1F
(0000000688.744359) vcan01 014#04839B7FF8101E1E
(0000000688.987772) vcan11 017#0784FF7FF8101D1D
(0000000689.068187) vcan11 018#0882A57FF8281D1D
(0000000689.148799) vcan11 019#0981577FF8181D1E
(0000000689.227437) vcan02 01A#0A763E7FF8181E1C
(0000000689.307781) vcan02 01B#0B48087FF8131E1F
(0000000689.387893) vcan02 01C#0CDC517FF8131E1F
```

The other 60 frames of the 25 s capture are `FF FF FF FF FF FF FF FD` (the script prints every frame that is not).
The full candump file was copied after the next re-plug (60 FD frames to IDs 1-15 on each of the four buses, 10 replies).

## Result

- Same as the 2026-10-15 09:28 check: 10 motors answer, each on its expected bus — FR (vcan01) 4; FL (vcan02) 10, 11,
  12; RL (vcan11) 7, 8, 9; RR (vcan12) 1, 2, 3. Driver FD_ONLY, nothing armed, `/motor_status` and `/imu/data` 50 Hz.
- IMU at rest now reads z +9.80 m/s^2 (09:28 it read -9.74 with the module upside down on the desk); whether it is
  now mounted on the dog, and which axis points forward, is UNKNOWN (not asked, no tilt test).
- Cleanup (IPC uptime 815 s, after another re-plug): `~/.ssh/authorized_keys`, `~/dexmart_check.sh`,
  `~/dexmart_check.log`, `~/dexmart_discover.log` removed; `~/.ssh/` is empty and a key login now fails with
  `Permission denied (publickey,password)`. Left on the IPC: `~/.lesshst` (not created by Claude), the ros2 CLI logs of
  this check under `~/.ros/log`. Laptop `disable_ipv6` back to 1 is the operator's (or a laptop reboot).

## Full candump, verbatim

```
(0000000688.500505) vcan01 001#FFFFFFFFFFFFFFFD
(0000000688.501152) vcan02 001#FFFFFFFFFFFFFFFD
(0000000688.502020) vcan11 001#FFFFFFFFFFFFFFFD
(0000000688.503473) vcan12 001#FFFFFFFFFFFFFFFD
(0000000688.504750) vcan12 011#017F627FF8181E1F
(0000000688.581751) vcan01 002#FFFFFFFFFFFFFFFD
(0000000688.581737) vcan02 002#FFFFFFFFFFFFFFFD
(0000000688.584076) vcan11 002#FFFFFFFFFFFFFFFD
(0000000688.584065) vcan12 002#FFFFFFFFFFFFFFFD
(0000000688.586500) vcan12 012#027CA07FF8201D1E
(0000000688.662144) vcan02 003#FFFFFFFFFFFFFFFD
(0000000688.662366) vcan01 003#FFFFFFFFFFFFFFFD
(0000000688.664384) vcan12 003#FFFFFFFFFFFFFFFD
(0000000688.664640) vcan11 003#FFFFFFFFFFFFFFFD
(0000000688.665626) vcan12 013#032DB07FF8041D1F
(0000000688.742984) vcan01 004#FFFFFFFFFFFFFFFD
(0000000688.743000) vcan02 004#FFFFFFFFFFFFFFFD
(0000000688.744359) vcan01 014#04839B7FF8101E1E
(0000000688.745172) vcan12 004#FFFFFFFFFFFFFFFD
(0000000688.745343) vcan11 004#FFFFFFFFFFFFFFFD
(0000000688.823364) vcan01 005#FFFFFFFFFFFFFFFD
(0000000688.823594) vcan02 005#FFFFFFFFFFFFFFFD
(0000000688.825816) vcan11 005#FFFFFFFFFFFFFFFD
(0000000688.825826) vcan12 005#FFFFFFFFFFFFFFFD
(0000000688.903959) vcan02 006#FFFFFFFFFFFFFFFD
(0000000688.904475) vcan01 006#FFFFFFFFFFFFFFFD
(0000000688.906160) vcan11 006#FFFFFFFFFFFFFFFD
(0000000688.906332) vcan12 006#FFFFFFFFFFFFFFFD
(0000000688.984750) vcan02 007#FFFFFFFFFFFFFFFD
(0000000688.985207) vcan01 007#FFFFFFFFFFFFFFFD
(0000000688.986691) vcan11 007#FFFFFFFFFFFFFFFD
(0000000688.986868) vcan12 007#FFFFFFFFFFFFFFFD
(0000000688.987772) vcan11 017#0784FF7FF8101D1D
(0000000689.065504) vcan02 008#FFFFFFFFFFFFFFFD
(0000000689.065847) vcan01 008#FFFFFFFFFFFFFFFD
(0000000689.067232) vcan11 008#FFFFFFFFFFFFFFFD
(0000000689.067397) vcan12 008#FFFFFFFFFFFFFFFD
(0000000689.068187) vcan11 018#0882A57FF8281D1D
(0000000689.145805) vcan02 009#FFFFFFFFFFFFFFFD
(0000000689.146083) vcan01 009#FFFFFFFFFFFFFFFD
(0000000689.147785) vcan11 009#FFFFFFFFFFFFFFFD
(0000000689.147954) vcan12 009#FFFFFFFFFFFFFFFD
(0000000689.148799) vcan11 019#0981577FF8181D1E
(0000000689.226167) vcan02 00A#FFFFFFFFFFFFFFFD
(0000000689.226973) vcan01 00A#FFFFFFFFFFFFFFFD
(0000000689.227437) vcan02 01A#0A763E7FF8181E1C
(0000000689.228303) vcan11 00A#FFFFFFFFFFFFFFFD
(0000000689.228467) vcan12 00A#FFFFFFFFFFFFFFFD
(0000000689.306520) vcan02 00B#FFFFFFFFFFFFFFFD
(0000000689.307282) vcan01 00B#FFFFFFFFFFFFFFFD
(0000000689.307781) vcan02 01B#0B48087FF8131E1F
(0000000689.308816) vcan11 00B#FFFFFFFFFFFFFFFD
(0000000689.308952) vcan12 00B#FFFFFFFFFFFFFFFD
(0000000689.386861) vcan02 00C#FFFFFFFFFFFFFFFD
(0000000689.387596) vcan01 00C#FFFFFFFFFFFFFFFD
(0000000689.387893) vcan02 01C#0CDC517FF8131E1F
(0000000689.389396) vcan11 00C#FFFFFFFFFFFFFFFD
(0000000689.389385) vcan12 00C#FFFFFFFFFFFFFFFD
(0000000689.467512) vcan02 00D#FFFFFFFFFFFFFFFD
(0000000689.467936) vcan01 00D#FFFFFFFFFFFFFFFD
(0000000689.469832) vcan11 00D#FFFFFFFFFFFFFFFD
(0000000689.469903) vcan12 00D#FFFFFFFFFFFFFFFD
(0000000689.547869) vcan02 00E#FFFFFFFFFFFFFFFD
(0000000689.548193) vcan01 00E#FFFFFFFFFFFFFFFD
(0000000689.550360) vcan12 00E#FFFFFFFFFFFFFFFD
(0000000689.550520) vcan11 00E#FFFFFFFFFFFFFFFD
(0000000689.628208) vcan02 00F#FFFFFFFFFFFFFFFD
(0000000689.628435) vcan01 00F#FFFFFFFFFFFFFFFD
(0000000689.630854) vcan12 00F#FFFFFFFFFFFFFFFD
(0000000689.631028) vcan11 00F#FFFFFFFFFFFFFFFD
```
