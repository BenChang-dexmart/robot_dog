#!/usr/bin/env python3
"""Shared-bus identification: which motor ID is which physical joint? Operator-run. Default = DRY RUN.

Transmits ONLY the Exit-Motor-Mode frame (FF FF FF FF FF FF FF FD) to each listed ID, round-robin, at
--hz per ID (default 5, max 10, the project's safe-poll limit). Motors are not energized. Move ONE joint
by hand and watch which ID's raw position changes (marked MOVING). No FC, no MIT command.
Shows the RAW 16-bit position code and its change, NOT radians: the scale (07-23) may differ per motor.
Logs (flushed): <stamp>_scan_samples.csv, <stamp>_scan_summary.json. --simulate = offline mock only.
"""
import argparse
import csv
import json
import os
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("--ids", default="1-10", help="e.g. 1-10 or 1,2,3,6 (1..15)")
ap.add_argument("--hz", type=float, default=5.0, help="FD pings per second PER ID (max 10)")
ap.add_argument("--duration", type=float, default=120.0)
ap.add_argument("--move-counts", type=int, default=150, help="raw-code change that counts as MOVING")
ap.add_argument("--iface", default="can0")
ap.add_argument("--tag", default="")
ap.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
ap.add_argument("--send", action="store_true", help="really transmit FD on CAN")
ap.add_argument("--simulate", action="store_true", help="offline mock, no CAN")
a = ap.parse_args()


def parse_ids(s):
    out = []
    for part in s.split(","):
        if "-" in part:
            lo, hi = part.split("-")
            out += list(range(int(lo), int(hi) + 1))
        else:
            out.append(int(part))
    return sorted(set(out))


ids = parse_ids(a.ids)
if not ids or any(not 1 <= i <= 15 for i in ids) or not 0 < a.hz <= 10 or a.duration > 900:
    sys.exit("refuse: ids must be within 1..15, 0<hz<=10, duration<=900")
FD = bytes.fromhex("FFFFFFFFFFFFFFFD")
if not a.send and not a.simulate:
    print(f"DRY RUN (no CAN). Would send only FD ({FD.hex(' ').upper()}) to IDs {ids} at {a.hz} Hz each "
          f"({len(ids) * a.hz:.0f} frames/s total) on {a.iface}; motors not energized.")
    sys.exit(0)

t_sim = [0.0]


def now():
    return t_sim[0] if a.simulate else time.time()


if a.simulate:
    class FakeBus:
        def __init__(self):
            self.last = None

        def send(self, msg):
            self.last = msg

        def recv(self, timeout=0):
            t_sim[0] += 0.002
            mid = self.last
            if mid is None or mid in (5,):  # ID 5: silent, like a missing motor
                return None
            p = 30000 + (int(t_sim[0] * 900) if mid == 3 and 8 < t_sim[0] < 40 else 0)  # ID 3 is being moved by hand
            return type("M", (), {"arbitration_id": 0x10 + mid, "data": bytes([mid, p >> 8, p & 0xFF, 0x7F, 0xF7, 0xFF, 30, 30])})()

        def shutdown(self):
            pass
    bus = FakeBus()
else:
    import can
    bus = can.Bus(interface="socketcan", channel=a.iface)


def ping(mid):
    if a.simulate:
        bus.send(mid)
    else:
        bus.send(can.Message(arbitration_id=mid, data=FD, is_extended_id=False))
    end = now() + 0.02
    while True:
        m = bus.recv(0.01)
        if m is not None and m.arbitration_id == 0x10 + mid and len(m.data) == 8:
            return (m.data[1] << 8) | m.data[2], m.data[0] & 0x0F
        if a.simulate or now() >= end:
            return None


os.makedirs(a.log_dir, exist_ok=True)
stamp = time.strftime("%Y%m%d_%H%M%S") + ("_sim" if a.simulate else "") + (f"_{a.tag}" if a.tag else "")
base = os.path.join(a.log_dir, stamp + "_scan")
f_s = open(base + "_samples.csv", "w", newline="")
w = csv.writer(f_s)
w.writerow(["t_s", "id", "p_raw", "id_nibble"])
first, cur, got, sent, moved = {}, {}, {i: 0 for i in ids}, {i: 0 for i in ids}, {i: 0 for i in ids}
t0 = now()
last_print = -1.0
print(f"scanning IDs {ids} at {a.hz} Hz each; move ONE joint by hand slowly. Ctrl+C to finish. logs: {base}_*")
try:
    while now() - t0 < a.duration:
        tick = now()
        for mid in ids:
            sent[mid] += 1
            r = ping(mid)
            if r is not None:
                p_raw, nib = r
                got[mid] += 1
                first.setdefault(mid, p_raw)
                cur[mid] = p_raw
                if abs(p_raw - first[mid]) >= a.move_counts:
                    moved[mid] += 1
                w.writerow([f"{now() - t0:.3f}", mid, p_raw, nib])
            if not a.simulate:
                time.sleep(0.005)
        f_s.flush()
        if now() - last_print >= 1.0:
            last_print = now()
            cells = []
            for mid in ids:
                if mid in cur:
                    d = cur[mid] - first[mid]
                    cells.append(f"{mid}:{cur[mid]:5d}({d:+5d}){'*' if abs(d) >= a.move_counts else ' '}")
                else:
                    cells.append(f"{mid}:  --  ")
            print(f"t={now() - t0:5.0f}s  " + "  ".join(cells))
        if not a.simulate:
            time.sleep(max(0.0, tick + 1.0 / a.hz - now()))
except KeyboardInterrupt:
    print("\nCtrl+C")
finally:
    f_s.close()
    bus.shutdown()
    summary = {"category": "MOCK (not hardware)" if a.simulate else "manual bench, FD only (motors not energized), not ROS 2",
               "note": "raw 16-bit position codes; scale (07-23) per motor unknown -> not radians",
               "ids": ids, "hz_per_id": a.hz, "move_counts": a.move_counts,
               "responded": {str(i): f"{got[i]}/{sent[i]}" for i in ids},
               "moved_samples": {str(i): moved[i] for i in ids},
               "first_raw": {str(i): first.get(i) for i in ids}, "last_raw": {str(i): cur.get(i) for i in ids}}
    with open(base + "_summary.json", "w") as f:
        json.dump(summary, f, indent=2)
    print("\n=== summary ===")
    for i in ids:
        tag = "NO RESPONSE" if got[i] == 0 else ("MOVED" if moved[i] else "static")
        print(f"  ID {i:2d}: responded {got[i]}/{sent[i]}  moved-samples {moved[i]:3d}  -> {tag}")
