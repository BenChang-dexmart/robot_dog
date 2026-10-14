#!/bin/bash
# Name and bring up the CAN interfaces by bus role (dexmart-can.service, as root). The drivers do not wait for it.
# On a gs_usb failure every gs_usb adapter is left down; on an on-board failure only the IMU interface is (systemd retries
# every 10 s, Restart=on-failure in dexmart-can.service).
# The IMU bus may be an on-board interface (a CAN name that exists and is not gs_usb, e.g. can0 = mttcan): it is set up at
# IMU_CAN_BITRATE (classical CAN, restart-ms 100, not listen-only), never renamed or probed, and left untouched when already
# up at that bitrate. The on-board case sends no frames either. The motor bus is never on-board: a MOTOR_CAN_INTERFACE that
# names an existing non-gs_usb interface gets no on-board handling (the gs_usb logic runs and fails on the name clash).
# Either gs_usb adapter may be on either bus: the adapter that hears IMU frames is the IMU bus, the other one the motor bus.
# Sends no frames: the gs_usb probe is listen-only (no ACK, no error flags on the bus), one candump frame, one bitrate.
# Never try another bitrate: a bitrate sweep hung these adapters' firmware on 2026-10-12.
# An adapter already named after a wanted role and up is a running bus: left untouched, its role counts as resolved.
# To re-detect: stop dexmart-robot, `ip link set <name> down` for both adapters, then restart dexmart-can.
set -u
SYSFS=${DEXMART_SYSFS_NET:-/sys/class/net}
WAIT=${DEXMART_CAN_WAIT_S:-30}
MOTOR=${MOTOR_CAN_INTERFACE:-}
IMU=${IMU_CAN_INTERFACE:-}
MOTOR_RATE=${MOTOR_CAN_BITRATE:-1000000}
IMU_RATE=${IMU_CAN_BITRATE:-500000}
if [ -z "$MOTOR" ] && [ -z "$IMU" ]; then
  echo "dexmart-can: no CAN role wanted (MOTOR_CAN_INTERFACE and IMU_CAN_INTERFACE blank), nothing done"
  exit 0
fi
# 280 = ARPHRD_CAN and driver gs_usb: excludes the on-board can0 (mttcan) and every non-CAN interface
is_gs_usb() {   # is_gs_usb <sysfs dir>
  local drv
  [ "$(cat "$1/type" 2>/dev/null)" = 280 ] || return 1
  drv=$(basename "$(readlink -f "$1/device/driver" 2>/dev/null)")
  [ "$drv" = gs_usb ]
}
is_up() {   # IFF_UP (0x1) in the flags of <name>; a missing file means not up
  local f
  f=$(cat "$SYSFS/$1/flags" 2>/dev/null) || return 1
  (( (f & 1) == 1 ))
}
KEEP=()   # adapters already named after a wanted role and up: never touched below
for role in MOTOR IMU; do
  name=${!role}
  [ -n "$name" ] && [ -d "$SYSFS/$name" ] && is_gs_usb "$SYSFS/$name" && is_up "$name" || continue
  KEEP+=("$name")
  echo "dexmart-can: $name already up, left untouched"
  printf -v "$role" '%s' ""   # the role is resolved by the running adapter
done
# motors on the USB2CAN vcans (MOTOR_CAN_INTERFACES, set in robot.env): no gs_usb motor bus is expected.
# Done after the KEEP pass, so a running gs_usb motor bus is still left alone.
[ -n "${MOTOR_CAN_INTERFACES:-}" ] && MOTOR=""
# on-board pass (IMU bus only), before the gs_usb logic: the interface is never renamed or probed.
# A failure exits here, so no gs_usb adapter is touched.
onboard() {   # onboard <name> <bitrate>
  local name=$1 rate=$2 info="" cur=""
  if is_up "$name"; then
    info=$(ip -details link show "$name" 2>/dev/null)   # read once: the bitrate and the listen-only flag both come from it
    cur=$(awk '{ for (i = 1; i < NF; i++) if ($i == "bitrate") { print $(i + 1); exit } }' <<< "$info")
    if [ "$cur" = "$rate" ] && [[ $info != *LISTEN-ONLY* ]]; then echo "dexmart-can: $name (on-board) already up at $rate, left untouched"; return 0; fi
  fi
  ip link set "$name" down || { echo "dexmart-can: $name (on-board): down failed"; exit 1; }
  ip link set "$name" type can bitrate "$rate" restart-ms 100 listen-only off || { echo "dexmart-can: $name (on-board): bitrate $rate failed"; exit 1; }
  ip link set "$name" up || { echo "dexmart-can: $name (on-board): up failed"; exit 1; }
  echo "dexmart-can: $name (on-board) up at $rate"
}
# a device link excludes the virtual vcan/vxcan, which are type 280 too and have no device
if [ -n "$IMU" ] && [ -d "$SYSFS/$IMU" ] && [ -e "$SYSFS/$IMU/device" ] && [ "$(cat "$SYSFS/$IMU/type" 2>/dev/null)" = 280 ] && ! is_gs_usb "$SYSFS/$IMU"; then
  onboard "$IMU" "$IMU_RATE"
  IMU=""   # the IMU role is resolved by the on-board interface
fi
if [ -z "$MOTOR" ] && [ -z "$IMU" ]; then
  echo "dexmart-can: all wanted roles resolved, nothing left to set up"
  exit 0
fi
want=0; [ -n "$MOTOR" ] && want=$((want + 1)); [ -n "$IMU" ] && want=$((want + 1))

candidates() {
  local d name k kept
  for d in "$SYSFS"/*; do
    is_gs_usb "$d" || continue
    name=$(basename "$d")
    kept=0
    for k in "${KEEP[@]}"; do [ "$k" = "$name" ] && kept=1; done
    [ "$kept" -eq 1 ] && continue
    echo "$name"
  done
  return 0
}
fail() {   # every candidate down, then stop
  echo "dexmart-can: $*"
  local c
  for c in $(candidates); do ip link set "$c" down 2>/dev/null; done
  exit 1
}
tmp_name() {   # lowest dxcanN that is not taken
  local n=0
  while [ -e "$SYSFS/dxcan$n" ]; do n=$((n + 1)); done
  echo "dxcan$n"
}

# USB adapters enumerate late: poll each second until there are enough candidates, then continue with what exists
mapfile -t CAND < <(candidates)
waited=0
while [ "${#CAND[@]}" -lt "$want" ] && [ "$waited" -lt "$WAIT" ]; do
  sleep 1; waited=$((waited + 1)); mapfile -t CAND < <(candidates)
done
[ "${#CAND[@]}" -gt 0 ] || fail "no gs_usb CAN adapter found"
# a second adapter may enumerate a moment later: one more look (no sleep when DEXMART_CAN_WAIT_S=0)
if [ "$WAIT" -gt 0 ]; then sleep 1; mapfile -t CAND < <(candidates); fi

# passive probe at the IMU bitrate only: returns 0 = heard IMU frames, 1 = silent, 2 = ip or candump error
probe() {
  local c=$1 out st
  ip link set "$c" down && ip link set "$c" type can bitrate "$IMU_RATE" listen-only on && ip link set "$c" up || return 2
  out=$(timeout 1.5 candump -n 1 "$c" 2>/dev/null); st=$?   # no -e: error frames do not count
  ip link set "$c" down || return 2
  case $st in
    0) [ -n "$out" ] && return 0; return 1 ;;
    124) return 1 ;;   # timeout expired: silent bus
    *) return 2 ;;     # e.g. 127: candump missing
  esac
}
HEARD=(); SILENT=()
for c in "${CAND[@]}"; do
  probe "$c"; r=$?
  [ "$r" -ne 2 ] || fail "probe of $c failed (ip or candump; is can-utils installed?)"
  if [ "$r" -eq 0 ]; then HEARD+=("$c"); else SILENT+=("$c"); fi
done

[ "${#HEARD[@]}" -le 1 ] || fail "more than one adapter hears the IMU bus (${HEARD[*]})"
rc=0
IMU_DEV=""
if [ -n "$IMU" ]; then
  if [ "${#HEARD[@]}" -eq 1 ]; then IMU_DEV=${HEARD[0]}
  elif [ -n "$MOTOR" ] && [ "${#CAND[@]}" -eq 1 ]; then
    # the only adapter in the system is the motor bus; the IMU bus stays unnamed until its adapter appears
    echo "dexmart-can: IMU not heard on any adapter (check IMU power and cable); the only adapter is taken as the motor bus"
  else echo "dexmart-can: IMU not heard on any adapter (check IMU power and cable)"; rc=1; fi
fi
MOTOR_DEV=""
if [ -n "$MOTOR" ]; then
  if [ "${#SILENT[@]}" -eq 1 ]; then MOTOR_DEV=${SILENT[0]}
  elif [ "${#SILENT[@]}" -eq 0 ]; then fail "no adapter left for the motor bus"
  else fail "cannot tell which adapter is on the motor bus (IMU not heard); power the IMU or unplug the unused adapter"; fi
fi

[ "$rc" -eq 0 ] || fail "not every wanted role resolved; all adapters left down"
apply() {   # apply <current name> <target name> <bitrate>
  local dev=$1 name=$2 rate=$3 serial
  ip link set "$dev" name "$name" || fail "rename $dev to $name failed"
  ip link set "$name" type can bitrate "$rate" listen-only off || fail "$name: bitrate $rate failed"
  ip link set "$name" up || fail "$name: up failed"
  serial=$(cat "$SYSFS/$name/device/../serial" 2>/dev/null || echo unknown)
  echo "dexmart-can: $name up at $rate (adapter serial $serial)"
}
if [ -n "$IMU_DEV$MOTOR_DEV" ]; then
  # rename every candidate to a free temp name first, so a target name held by another adapter cannot collide
  for i in "${!CAND[@]}"; do
    old=${CAND[$i]}; t=$(tmp_name)
    ip link set "$old" name "$t" || fail "rename $old to $t failed"
    [ "$old" = "$IMU_DEV" ] && IMU_DEV=$t
    [ "$old" = "$MOTOR_DEV" ] && MOTOR_DEV=$t
    CAND[$i]=$t
  done
  for c in "${CAND[@]}"; do
    [ "$c" = "$IMU_DEV" ] || [ "$c" = "$MOTOR_DEV" ] && continue
    echo "dexmart-can: $c not assigned, stays down"
  done
  [ -z "$IMU_DEV" ] || apply "$IMU_DEV" "$IMU" "$IMU_RATE"
  [ -z "$MOTOR_DEV" ] || apply "$MOTOR_DEV" "$MOTOR" "$MOTOR_RATE"
fi
exit $rc
