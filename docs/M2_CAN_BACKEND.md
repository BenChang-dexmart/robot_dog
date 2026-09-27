# M2 SocketCAN Backend: Offline Implementation Record

## Scope and current stop point

M2 adds a REAL CAN backend for receive, interface diagnostics, FD-only discovery/polling, feedback routing and manual joint mapping. The implementation and tests in this record are offline. **No interface was opened, no `ip` query was run against `can0`, and no physical CAN frame was transmitted.** Hardware Gate A has not been run and requires separate operator approval.

> Scope note: the statement above records the M2 motor-backend implementation snapshot. A separate HI14 RX-only hardware Gate A later passed on 2026-09-24, and separate manual Raw MIT Motor 6 tests were performed. Neither result validates the M2 ROS 2 motor backend against real CAN. See [`2026-09-24 Engineering Progress`](progress/2026-09-24_hardware_ros2_progress.md).

REAL CAN mode displays `MOTION LOCKED`. Connect is status/RX only. The M2 worker exposes only one physical transmit capability: standard CAN ID `motor_id` with payload `FF FF FF FF FF FF FF FD`. It does not import or call MIT command, Enter Motor Mode, or Set Zero encoders. `SocketCANTransport` remains the existing transport and is owned once by one worker thread.

The worker permits that FD action only when its latest read-only interface status says link UP, bitrate 1 Mbps, listen-only off, and CAN state ERROR-ACTIVE. If any part is missing or differs, it displays the diagnostic and keeps TX locked. It never changes Linux interface settings or invokes `sudo`.

## Operator-visible M2 functions

- **Connect:** runs read-only Linux status inspection, opens the selected SocketCAN interface and starts RX. It sends no frame.
- **Discover Motors:** requires an explicit confirmation dialog and sends one FD frame for each ID `0x01` through `0x0F`, waiting for feedback ID `0x10 + motor_id` after each probe.
- **Safe Feedback Poll:** an explicit start/stop action that sends FD only, at 5 Hz per detected or configured supported ID by default. UI labels it `SAFE DISABLED POLL · FD ONLY · SERVO OFF`.
- **Disable:** submits FD only for the selected configured supported ID.
- **E-stop:** latches the GUI, clears command targets, stops polling/discovery, and queues FD only for configured/detected supported IDs. This software behavior is not a physical emergency stop.
- **Mapping / Commissioning:** shows detected IDs, feedback status/error, live position/velocity and per-frame position delta. The operator chooses a generic joint slot and saves `joint_name` / `motor_id`; no automatic mapping or ID rewrite occurs.

IDs above `0x0F` remain `SPEC_UNRESOLVED_HIGH_MOTOR_ID_FEEDBACK` and cannot be discovered, polled, or assigned to M2 runtime. Joint direction, zero offset, limits, and physical joint identity remain unverified.

## Offline evidence

Fake transport tests cover connect-without-TX, IDs `0x01`–`0x0F` discovery, Node 6 feedback ID `0x016`, unknown feedback, duplicate/collision warnings, CAN counter changes, FD-only safe poll/stop/disable/E-stop, manual mapping/config save, and REAL CAN movement-control locks. A static AST test enforces that the M2 module has one `transport.send()` call and its payload argument is the fixed FD constant. Existing MIT codec regression remains unchanged, including the Node 6 velocity payload test.

These tests do not demonstrate that motors respond to FD, that feedback is unsolicited or periodic, or that any physical joint is mapped. Passive RX may remain empty; Gate B discovery is the first approved M2 operation that would transmit, and it also requires separate approval.

## Future Hardware Gate A: Connect only

Run only after explicit operator approval and on the intended Linux host:

```bash
cd Can_control
python3 -m can_control.mit_panel --config config/motors.json
```

In the GUI, select **REAL CAN**, enter the confirmed interface name, and click **Connect** only. Do not use Discover, Safe Feedback Poll, Disable, or E-stop during Gate A. Capture the displayed interface UP/DOWN state, CAN state, bitrate, RX/TX packets, RX/TX errors, dropped packets, bus-error count, and RX/TX rates. Then click Disconnect and report the result. No bitrate setup command is part of this gate; interface configuration remains the operator's responsibility.

Stop after Gate A and report before any Gate B request. Gate B requires separate approval for confirmed FD-only discovery. Gate C requires separate approval for low-rate FD-only polling and manual movement of joints by hand with Servo OFF.
