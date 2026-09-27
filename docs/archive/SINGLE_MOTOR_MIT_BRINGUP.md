# Single Motor Raw MIT Bring-up Audit

**Scope:** Robot Linux → SocketCAN → CAN bus → OMS2 servo drive → one PJI106, using the raw 8-byte OMX MIT protocol. No physical motor operation was performed during this audit.

## Source documents

| Document | Use in this work |
|---|---|
| `Robot dog tech file/OMX MIT Mode-v7-20260611.pdf` (11 pages) | Runtime wire protocol: command IDs, special commands, ranges, encoding, feedback, faults, and control law. |
| `Robot dog tech file/PJI106-T10R9N-DE-NB-CN-FS-A0_20260507.pdf` (6 pages) | Joint/drive ratings, CAN connector and termination switch, STO pins, supply and protection information. The OMS2 section marks the specification preliminary. |
| `Robot dog tech file/DEXMART CANopen 說明-v8-20260115.pdf` (173 pages) | Parameter address and value reference only. Its CiA402 and Basic Joint Control runtime examples are excluded. |

The CANopen Rev 8 parameter references used here are `09-19` → `3009h:13h` (RS485/CAN ID), `09-22` → `3009h:16h` (CAN baud rate; value `4` means 1000 kbit/s), and `09-32` → `3009h:20h` (CAN selection; value `1`). It calls out a power cycle after parameter changes and an approximate 100,000 write limit per EEPROM parameter. Parameter changes must be explicit commissioning operations; runtime startup must not write EEPROM.

The CANopen document's TwinCAT example sets `01-11=5` for `CIA402_CAN`. That is not this runtime. Raw MIT requires `01-11=6`. CANopen §17.12 “Basic Joint Control” uses `6060h=-1`, `6040h`, `6041h`, RPDO and TPDO; none of those belong on this control path. CANopen is not a motor runtime dependency here.

## Protocol understanding

- MIT command CAN ID is the confirmed motor Node ID. Feedback CAN ID is `0x10 + motor_id`. The legal IDs in v7 are `0x01–0x0F`, `0x21–0x2F`, `0x41–0x4F`, and `0x61–0x6F`. The currently attached motor ID must be read or otherwise confirmed for that hardware; do not infer it from a GUI default.
- Enter, Exit, and Set Zero each use CAN ID `motor_id` and payloads ending in `FC`, `FD`, and `FE`, respectively, with the preceding six bytes all `FF`. Set Zero is explicit and requires a confirmed mechanical position. It must never happen at connect, startup, or enable.
- Command field widths and protocol ranges are `p: 16 bits [-12.5, 12.5] rad`, `v: 12 bits [-65, 65] rad/s`, `Kp: 12 bits [0, 500]`, `Kd: 12 bits [0, 5]`, and `torque: 12 bits [-18, 18] Nm`. These are wire-encoding ranges, not first-test operating limits.
- Quantization is `int(((x - min) / (max - min)) * ((1 << bits) - 1))`; the inverse is `uint / ((1 << bits) - 1) * (max - min) + min`. Inputs must be finite and inside the inclusive range. The codec rejects out-of-range input instead of clamping or wrapping.
- Packing is the v7 byte layout exactly: `p[15:8]`, `p[7:0]`, `v[11:4]`, `v[3:0]|Kp[11:8]`, `Kp[7:0]`, `Kd[11:4]`, `Kd[3:0]|torque[11:8]`, `torque[7:0]`.
- Feedback contains error/motor-ID byte, position, velocity, torque, MOS NTC byte, and motor NTC byte. Position, velocity, and torque use the same ranges as command encoding. Temperature values are reported as raw bytes because v7 does not define a physical conversion.
- Any nonzero MIT error code is a fault. The panel now reports the v7 fault name and latches normal Enable/MIT commands off for the rest of that panel process; explicit Disable remains available. A new normal feedback frame does not clear the latch.
- The drive control law is `tau = Kp*(p_des-p_actual) + Kd*(v_des-v_actual) + tau_ff`. No host-side alternative control law is added. The documents do not provide a guaranteed-safe first PJI106 gain pair.

## Existing implementation audit

| Area | Match / current state |
|---|---|
| `can_control/mit_codec.py` | Core 8-byte packing, legal Node ID validation, finite/range rejection, special payload bytes, feedback bit parsing, nominal ranges, and all 16 error names match the MIT v7 definitions. Existing code is retained. Added public `float_to_uint`, `uint_to_float`, `encode_mit_command`, `decode_mit_feedback`; old `pack_control` / `decode_feedback` entry points remain. Feedback exposes descriptive aliases and keeps temperatures raw. `pack_control` no longer assumes Node ID 6 when called without an ID. |
| Codec tests | Expanded with conversion range/type tests, special payload tests, feedback decode/error tests, and independently recalculated PDF examples. The test suite contains a named `SPEC_INCONSISTENCY` check for Example 2. |
| `can_control/socketcan_transport.py` | `open()` binds to the supplied interface and sends nothing; it does not bring the link up or configure bitrate. RX preserves frame flags and timestamps. TX reports host submission only. This is a transport, not a motor lifecycle/API. |
| `interface_status.py` | Reads Linux interface state, bitrate and listen-only status; rejects TX if bitrate differs from the caller's expected value or hardware listen-only state is unknown/on. |
| Single-motor panel | Startup and connect do not Enable, Set Zero, or send motion. It offers one-shot Enable/Disable/control with confirmations and session software bounds. It is still a historical Node 6 bench panel, not a ready Robot Linux runtime. |
| Fault handling | Fixed during this audit: the panel previously applied an unrelated fault-name map and did not block normal commands after a nonzero MIT error. It now uses the v7 names and a tested fault latch. |

## Specification inconsistencies

1. **MIT v7 Example 2 data bytes:** the prose lists `pos=3.14`, `vel=0`, `kp=100`, `kd=2`, `tau=0`, and raw values `A026`, `7FF`, `333`, `666`, `7FF`. Recalculation with the v7 formula and byte layout yields `A0 26 7F F3 33 66 67 FF`. The PDF instead prints `92 25 80 03 33 66 68 00`. The test preserves the PDF bytes only as the contradictory source value and asserts the encoder output from the formula.
2. **Feedback byte 0 for Node IDs above `0x0F`:** the legal-ID list includes IDs through `0x6F`, while the feedback description says `(error_code << 4) | motor_id` in one byte. As written, a full ID above `0x0F` overlaps the error nibble and cannot be represented unambiguously. The current decoder rejects those IDs until Dexmart confirms whether the feedback field is intended to use only the low motor-ID nibble or another rule. Node ID 6 is unaffected by this ambiguity.

Examples 1 and 3 are recomputed in tests and match the printed payloads: Example 1 `7F FF 89 D0 00 33 37 FF`; Example 3 `7F FF 7F F0 00 00 08 E3`.

## Mismatches and missing implementation

- The GUI hardcodes `NODE_ID=6`, `CONFIRMED_BITRATE=1_000_000`, displays `can0` as its initial SocketCAN interface, and labels confirmations as Node 6. Those are not acceptable configuration defaults for the current Robot Linux bring-up: interface, bitrate, and motor ID must be explicitly supplied and checked against the actual system/device.
- There is no small `SingleMotorMIT` lifecycle API yet. The transport does not combine connect/listen/enable/disable/set-zero/send/read-feedback, and it cannot read/confirm the drive parameters itself.
- Closing the current panel stops the receive worker and closes the bus; it does not best-effort send Exit Motor Mode. The eventual motor owner needs that explicit shutdown behavior, while clearly treating it as software disable rather than physical E-stop.
- The panel has no Set Zero operation. This is currently fail-safe (no automatic zero); any future operation must require a separate explicit confirmation.
- A successful SocketCAN `send()` means the host submitted a frame, not that OMS2/PJI106 received or executed it.
- Existing bench evidence records Node 6, 1 Mbps, CAN selection, and a mode read of 6 on a particular bench device/firmware. It is historical evidence, not confirmation of the currently connected motor or Robot Linux interface.

## Hardware parameters to confirm before bring-up

| Item | Required evidence |
|---|---|
| Robot Linux CAN interface | Actual interface name, SocketCAN type, `UP` state, active bitrate, controller state/error counters, and listen-only state from the target host. Do not assume `can0`. |
| Bitrate and protocol route | Read/confirm `09-22=4` (1 Mbps) and `09-32=1` (CAN); verify the live Linux interface is actually at 1 Mbps. No parameter writes at startup. |
| Motor identity and mode | Read/confirm `09-19` (Node ID) on the exact attached drive and `01-11=6` on its exact model/firmware. Do not substitute the CANopen `01-11=5` example. |
| Safety-related parameters | Read/confirm `03-05` Digital Duty, `07-23` MIT_PMax, `07-24` MIT_VMax, `07-25` MIT_TMax, and bit 0 of `05-30` MIT position protection. Do not overwrite them with maxima. |
| Drive and motor identity | Exact PJI106 and OMS2 variants, hardware/firmware revision, supply wiring, and any model-specific MIT support confirmation. |
| CAN wiring | J5/J6 CANH/CANL polarity, bus topology, and exactly two termination ends. OMS2 `SW1-1` enables its internal 120 Ω termination; set it only after checking the physical topology. |
| STO / stop capability | Verify how STO1/STO2 (5–30 VDC inputs) and STO-OUT are wired and tested; identify an independent, reachable physical stop/power isolation method. Software Disable is not an E-stop. |

Hardware references include 24–48 VDC drive supply, 15 A rated output and 45 A for 10 seconds maximum output, plus the joint drawing's 10 Nm continuous rating. These are hardware ratings, not approved test commands. The OMS2 sheet is preliminary. Mechanical clearance, current position, zero, direction, and approved Digital Duty/gain/position/velocity/torque limits remain unconfirmed.

## Minimum Single Motor Bring-up tasks

### Phase 1 — Communication only

1. On Robot Linux, inventory CAN interfaces and select the one physically connected to the motor bus; record its name, type, state, bitrate, error counters, and listen-only status.
2. Verify the interface bitrate against the drive's confirmed `09-22` value. `1 Mbps` is document-backed, but still requires live verification on Robot Linux and OMS2.
3. Configure/confirm true controller listen-only for passive capture, then use `candump` to record traffic. `candump` itself does not make a normal CAN controller listen-only.
4. Read/confirm the motor Node ID, `01-11=6`, CAN selection, and safety parameters listed above. Parameter reads are commissioning checks; there is no CANopen runtime layer.
5. Check CANH/CANL, bus termination, supply, fixture, STO and independent stop path. Do not proceed if any is unknown.
6. After those checks, explicitly send one Enter Motor Mode special frame. Connect/startup must remain transmit-free; Enable is never automatic.
7. Receive feedback at `0x10 + motor_id`; require standard classic CAN, DLC 8, matching reported ID nibble, and error code 0. Decode and record p/v/torque and raw temperature bytes. Any nonzero error is a fault and stops normal control.
8. Explicitly send Exit Motor Mode. Record both the host TX submission and observed feedback/drive response separately.

**Communication Bring-up PASS** means a verified Robot Linux SocketCAN link, confirmed configuration, valid decoded MIT feedback, no active fault, and explicit Disable completed. It does not mean movement or safety acceptance.

### Phase 2 — Movement, separately gated

Before any movement, confirm current position, mechanical clearance, zero reference, direction, PMax/VMax/TMax, Digital Duty, MIT position protection, STO, and independent stop. Begin with `p_des ≈ p_actual`; do not target zero by assumption. Use no gain values until a company engineer or formal PJI106 specification approves them for the fixture. At present the fixed first-test Kp/Kd choice is **NEED_CONFIRMATION**. No movement was performed as part of this work.

## Safety blockers and next code change

The current panel must not be treated as the target Robot Linux runtime until its fixed Node 6, `can0`, and 1 Mbps assumptions are removed. Best-effort Disable on exit is also not implemented. Other blockers are current motor/drive identity and mode/parameter readback, target-host CAN state/bitrate verification, correct termination/STO/E-stop checks, exact firmware support, and approved motion limits/gains.

**Recommended first code change:** replace the panel's constants/defaults with a required `SingleMotorConfig(interface, bitrate, motor_id)` that rejects missing or out-of-range values and checks the live interface before TX. Then put enable/disable, explicit zero, feedback/fault latch, and best-effort disable-on-disconnect behind one small single-motor owner API. The current offline codec tests can remain hardware-independent.
