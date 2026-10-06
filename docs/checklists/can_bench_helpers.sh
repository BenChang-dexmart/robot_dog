# Bench helpers for the operator's own terminal (bash).
#   cd ~/桌面/Dexmart/robot_dog && source docs/checklists/can_bench_helpers.sh
#
#   idle [seconds]  Two `ip` snapshots, no TX. OK only if $CAN_IFACE (default can0) is ERROR-ACTIVE and error-pass did not change.
#   pf <node-id>    Refuses unless $CAN_IFACE (default can0) is ERROR-ACTIVE. Runs one `node6_cli preflight` (read-only SDO)
#                   into a NEW evidence file; an existing file name gets a time suffix (never overwritten).
#   pfs <id> ...    pf for each id in order; stops at the first failure.
#
#   Other bus: CAN_IFACE=can1 before calling (robot dog on can1 from 2026-10-06; can0 = SDK bench).
# These only wrap the existing `node6_cli preflight`; they do not configure the interface.
# Written 2026-09-30. Tested offline with a fake `ip` and `python3` only, not on a real CAN bus.

idle() {
  local t="${1:-15}" a b s
  a=$(ip -details -statistics link show ${CAN_IFACE:-can0} | awk '/error-pass/{getline; print $5}')
  sleep "$t"
  b=$(ip -details -statistics link show ${CAN_IFACE:-can0} | awk '/error-pass/{getline; print $5}')
  s=$(ip -details -statistics link show ${CAN_IFACE:-can0} | awk '/can state/{print $3}')
  echo "state=$s  error-pass: $a -> $b  (${t}s 內未送任何 frame)"
  if [ "$s" = "ERROR-ACTIVE" ] && [ "$a" = "$b" ]; then echo "OK: 閒置乾淨，可以讀取"; else echo "STOP: 不要送 frame"; return 1; fi
}

pf() {
  local id="$1" s f rc
  [ -n "$id" ] || { echo "用法: pf <node-id>"; return 2; }
  [ -d docs/evidence ] || { echo "請先 cd 到 robot_dog/"; return 2; }
  s=$(ip -details -statistics link show ${CAN_IFACE:-can0} | awk '/can state/{print $3}')
  [ "$s" = "ERROR-ACTIVE" ] || { echo "STOP: ${CAN_IFACE:-can0} state=$s（不是 ERROR-ACTIVE），不送任何 frame"; return 1; }
  f="docs/evidence/$(date +%F)_preflight_id${id}.jsonl"
  [ -e "$f" ] && f="docs/evidence/$(date +%F)_preflight_id${id}_$(date +%H%M%S).jsonl"
  python3 -m can_control.node6_cli preflight --channel ${CAN_IFACE:-can0} --confirm-bitrate 1000000 --confirm-node-id "$id" --output "$f"
  rc=$?
  echo "--- 讀取後 ${CAN_IFACE:-can0}："
  ip -details -statistics link show ${CAN_IFACE:-can0} | awk '/can state/{print} /error-pass/{print; getline; print} /RX:/{print; getline; print} /TX:/{print; getline; print}'
  echo "證據檔: $f (exit $rc)"
  return $rc
}

pfs() {
  local id
  [ "$#" -gt 0 ] || { echo "用法: pfs <id> [<id> ...]"; return 2; }
  for id in "$@"; do
    pf "$id" || { echo "STOP: 停在 ID $id，後面的不讀"; return 1; }
  done
}
