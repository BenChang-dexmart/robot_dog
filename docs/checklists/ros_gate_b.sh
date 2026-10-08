#!/bin/bash
# ROS Gate B runner: ROS 2 motor driver on a real CAN interface, motor_tx_policy FD_ONLY (Exit Motor Mode only).
# Usage: docs/checklists/ros_gate_b.sh noload <seconds> <ros_domain_id> <interface> [poll_seconds=10]   e.g. noload 60 78 can1
#   No default interface: since 2026-10-06 can0 is the SDK bench and can1 the robot dog (audit 2026-10-07 #11).
#   The word noload is required: FD releases torque, so run this only when no motor holds a load (CLAUDE.md MUST).
#   Standing permission 2026-09-30 covers Gate B. Nothing here can enable a motor or send a MIT command.
#
# Bench sequence: motors powered and unloaded BEFORE starting (Discover needs them up). The script resets the
# interface (clears the ERROR-PASSIVE / REC 255 seen on 2026-09-30) and refuses to go on unless it is UP,
# ERROR-ACTIVE, 1 Mbps -> candump with error frames -> FD_ONLY launch -> probe: Discover, 5 Hz safe polling,
# stop, E-stop -> checks that every frame this host sent is FF FF FF FF FF FF FF FD to a motor ID.
# Real interfaces write a new dated folder under docs/evidence/ (append-only); a vcan* dry run writes to $TMPDIR.
set +u   # the ROS setup scripts reference unset variables
[ "$1" = noload ] || { echo "ABORT: first argument must be 'noload' (FD releases torque; confirm no motor holds a load)"; exit 2; }
SECS=${2:-60}; DOMAIN=${3:-78}; IFACE=${4:-}; POLL=${5:-10}
[ -n "$IFACE" ] || { echo "ABORT: name the interface (fourth argument), e.g. $0 noload 60 78 can1"; exit 2; }
case "$SECS$DOMAIN$POLL" in *[!0-9]*|"") echo "ABORT: seconds, domain and poll_seconds must be integers"; exit 2;; esac
# The probe needs about poll+27 s after the 12 s start wait; a shorter launch timeout would cut the E-stop step.
[ "$SECS" -ge $((POLL + 40)) ] || { echo "ABORT: seconds must be >= poll_seconds+40 (got $SECS, poll $POLL)"; exit 2; }
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
case $IFACE in
  vcan*) BASE=${TMPDIR:-/tmp}; TAG=DRYRUN_NOT_EVIDENCE;;   # a vcan dry run is not evidence
  *) BASE=$ROOT/docs/evidence; TAG=logs;;
esac
OUT="$BASE/$(date +%F)_ros_gate_b_$(date +%H%M%S)_$TAG"   # created only after the interface check below
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1} ROS_AUTOMATIC_DISCOVERY_RANGE=${DEXMART_DISCOVERY_RANGE:-LOCALHOST}   # Humble reads the first, Lyrical only the second (its setup.bash sets SUBNET)
# /usr/bin/python3 is used below: the shell python3 on this machine is a venv without rclpy (PROJECT_MEMORY P-18)

/usr/bin/python3 -c "from can_control import fence_stamp; ok, d = fence_stamp.stamp_status(); print('fence stamp:', d); raise SystemExit(0 if ok else 1)" \
  || { echo "ABORT: fence stamp invalid; run the offline test suite first"; exit 1; }
if pgrep -f 'dexmart_(motor|imu)_driver --ros-args' >/dev/null; then echo "ABORT: a DEXMART driver is already running"; exit 1; fi

# Literal interface names: the CAN guard accepts "ip link set" only on a name it can read, and it parses
# backquotes even inside comments, so this file has none.
case $IFACE in
  can0) sudo -n ip link set can0 down && sudo -n ip link set can0 type can bitrate 1000000 && sudo -n ip link set can0 up ;;
  can1) sudo -n ip link set can1 down && sudo -n ip link set can1 type can bitrate 1000000 && sudo -n ip link set can1 up ;;
  vcan*) echo "dry run on $IFACE: no reset" ;;
  *) echo "ABORT: add a literal reset line for $IFACE"; false ;;
esac || { echo "ABORT: interface reset failed"; exit 1; }
sleep 1
# Same reader the driver's TX interlock uses.
READY=$(/usr/bin/python3 -c "from can_control.interface_status import inspect_interface as i; s = i('$IFACE'); print(s.operstate, s.can_state, s.bitrate, s.listen_only)" 2>&1)
echo "$IFACE after reset: $READY"
[ "$READY" = "UP ERROR-ACTIVE 1000000 False" ] || { echo "ABORT: $IFACE must be UP ERROR-ACTIVE 1000000 listen_only=False before any FD"; exit 1; }
mkdir -p "$BASE" && mkdir "$OUT" || { echo "ABORT: cannot create $OUT (exists? evidence is append-only)"; exit 1; }
echo "$IFACE after reset: $READY" > "$OUT/${IFACE}_ready.txt"
echo "$0 $* | $(date -Is) | iface=$IFACE tx_policy=FD_ONLY domain=$DOMAIN | $TAG" > "$OUT/command.txt"

stat() {
  echo "== $IFACE $1 $(date +%T)"
  ip -details -statistics link show "$IFACE" | grep -E "can state|re-started"
  ip -details -statistics link show "$IFACE" | grep -A1 "re-started" | tail -1
  ip -statistics link show "$IFACE" | tail -4
}
txcount() { /usr/bin/python3 -c "from can_control.interface_status import inspect_interface as i; print(i('$IFACE').tx_packets)"; }
stat before | tee "$OUT/${IFACE}_before.txt"
TX0=$(txcount)

# Error frames included (#FFFFFFFF error mask): controller-state error frames carry TEC in data[6], REC in data[7].
candump -L "$IFACE,0:0,#FFFFFFFF" > "$OUT/candump_${IFACE}.log" 2>"$OUT/candump.err" &
CD=$!
sleep 1
timeout -s INT "$SECS" ros2 launch dexmart_bringup system.launch.py \
  motor_backend:=socketcan motor_can_interface:="$IFACE" imu_backend:=mock motor_tx_policy:=FD_ONLY \
  > "$OUT/launch.log" 2>&1 &
LP=$!
sleep 12
echo "== nodes in ROS domain $DOMAIN (must be only this gate's two drivers)"; ros2 node list 2>/dev/null | tee "$OUT/nodes.txt"
/usr/bin/python3 "$ROOT/docs/checklists/ros_gate_b_probe.py" "$POLL" 2>&1 | tee "$OUT/probe.txt"
wait $LP; echo "launch rc=$? (124 = timeout sent SIGINT)"
sleep 2
for p in $(pgrep -f 'dexmart_(motor|imu)_driver --ros-args'); do echo "leftover driver $p, SIGINT"; kill -INT "$p"; done
sleep 1   # a leftover driver's shutdown FD must still land in the capture
kill -INT $CD 2>/dev/null; wait $CD 2>/dev/null
stat after | tee "$OUT/${IFACE}_after.txt"
TX1=$(txcount)

# candump also sees this host's own frames (SocketCAN loopback), so the kernel TX count must equal the FD frames.
/usr/bin/python3 - "$OUT/candump_${IFACE}.log" "$((TX1 - TX0))" <<'EOF' 2>&1 | tee "$OUT/tx_check.txt"
import re, sys
from collections import Counter
fd, bad, feedback, boot, errors, other, unparsed = Counter(), [], Counter(), Counter(), [], [], []
for line in open(sys.argv[1]):
    m = re.match(r"\((\S+)\) \S+ ([0-9A-F]+)#([0-9A-F]*)$", line.strip())
    if not m:
        unparsed.append(line.strip())
        continue
    ts, raw, data = m.groups()
    cid = int(raw, 16)
    if len(raw) == 8 and cid & 0x20000000:  # error frame
        b = bytes.fromhex(data).ljust(8, b"\0")
        errors.append(f"{ts} class=0x{cid & 0x1FFFFFFF:X} ctrl=0x{b[1]:02X} TEC={b[6]} REC={b[7]}")
    elif len(raw) == 3 and 0x01 <= cid <= 0x0F and data == "FFFFFFFFFFFFFFFD":
        fd[cid] += 1
    elif len(raw) == 3 and 0x01 <= cid <= 0x0F:
        bad.append(line.strip())
    elif len(raw) == 3 and 0x11 <= cid <= 0x1F:
        feedback[cid - 0x10] += 1
    elif len(raw) == 3 and 0x701 <= cid <= 0x77F and data == "00":
        boot[cid - 0x700] += 1
    else:
        other.append(line.strip())
tx = int(sys.argv[2])
print(f"FD frames to motor IDs: {sum(fd.values())} {dict(sorted(fd.items()))}; kernel TX packets during run: {tx}")
print(f"non-FD frames to motor IDs 0x01-0x0F: {len(bad)}", *bad[:20], sep="\n  ")
print(f"MIT feedback frames by motor ID: {dict(sorted(feedback.items()))}")
print(f"boot-up frames by node ID: {dict(sorted(boot.items()))}")
print(f"error frames: {len(errors)}", *errors[:40], sep="\n  ")
print(f"other frames: {len(other)}", *other[:20], sep="\n  ")
print(f"unparsed capture lines (RTR, FD, lowercase hex...): {len(unparsed)}", *unparsed[:10], sep="\n  ")
# Discover alone sends 15 FD frames, so zero TX means the gate did not run (no node ACKing, socket lock, TX interlock).
ok = not bad and tx > 0 and sum(fd.values()) == tx
print("ALL HOST TX IS FD:", "PASS" if ok else "FAIL (zero TX, count mismatch or a non-FD frame; see above)")
EOF
case $IFACE in vcan*) echo "== DRY RUN on $IFACE, NOT evidence; logs in $OUT";; *) echo "== evidence written to $OUT";; esac
