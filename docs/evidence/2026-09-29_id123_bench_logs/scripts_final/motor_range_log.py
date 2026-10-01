#!/usr/bin/env python3
"""Motor (--motor-id, default 6): record the joint's position range while YOU move it by hand. Operator-run. Default = DRY RUN.

Transmits ONLY the Exit-Motor-Mode frame (FF FF FF FF FF FF FF FD) at --hz (default 10, max 20) so the
drive answers with feedback; the motor is NOT energized (no FC, no MIT command). Because FD is
sent, the joint is not driven: move it by hand slowly through its full travel.
While running, press ONE key (no Enter needed):  u = mark current position as UPPER limit, l = LOWER limit,
n = free note (then type text + Enter), q = finish.  Min/max of the feedback position are also tracked automatically.
Feedback position is the raw MIT value (decoded with p +-3.2 rad from the ID 6 preflight); the zero offset
is UNKNOWN, so these numbers are NOT calibrated joint angles.
Logs (flushed each row): <stamp>_range_samples.csv, <stamp>_range_marks.csv, <stamp>_range_summary.json.
--simulate = offline mock (no CAN) only to test the logging.
"""
import argparse
import csv
import json
import math
import os
import select
import sys
import termios
import time
import tty

sys.path.insert(0, "/home/ben.chang@dexmart.local/桌面/Dexmart/中研院機器狗")
from motor_common import add_motor_args, note_foreign, resolve_motor  # noqa: E402
from can_control.mit_codec import (SpecialCommand, decode_feedback, float_to_uint,
                                   pack_special_command)



ap = argparse.ArgumentParser()
add_motor_args(ap)
ap.add_argument("--hz", type=float, default=10.0)
ap.add_argument("--duration", type=float, default=120.0, help="seconds; Ctrl+C or 'q' ends earlier")
ap.add_argument("--iface", default="can0")
ap.add_argument("--tag", default="")
ap.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
ap.add_argument("--send", action="store_true", help="really transmit FD on CAN")
ap.add_argument("--simulate", action="store_true", help="offline mock, no CAN")
a = ap.parse_args()
MOTOR_ID, LIMITS, RANGES = resolve_motor(a)
PMAX, VMAX, TMAX = RANGES["p"], RANGES["v"], RANGES["tff"]
SCALE_ASSUMED = RANGES["params_07_23_24_25"][0] == 0
if SCALE_ASSUMED:
    print(f"WARNING: 07-23=0 -> position scale ASSUMED = protocol default +-{PMAX} rad. Radians below are NOT trustworthy; "
          "the RAW 16-bit code is logged too. Rescale later: p_true = (raw/65535*2 - 1) * true_range.")
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
if not 1 <= a.hz <= 20 or a.duration > 600:
    sys.exit("refuse: 1<=hz<=20, duration<=600")

if not a.send and not a.simulate:
    print(f"DRY RUN (no CAN). Would send only FD ({FD.hex(' ').upper()}) at {a.hz} Hz for up to {a.duration}s "
          f"on {a.iface}; motor not energized; logs -> {a.log_dir}")
    sys.exit(0)

t_sim = [0.0]


def now():
    return t_sim[0] if a.simulate else time.time()


if a.simulate:
    class FakeBus:
        def send(self, msg):
            pass

        def recv(self, timeout=0):
            t_sim[0] += 1.0 / a.hz
            p = -0.9 + 0.5 * (1 + math.sin(t_sim[0] / 2)) / 2 * 1.5
            pu = float_to_uint(p, -PMAX, PMAX, 16)
            vu = float_to_uint(0.0, -VMAX, VMAX, 12)
            tu = float_to_uint(0.0, -TMAX, TMAX, 12)
            d = bytes([MOTOR_ID, pu >> 8, pu & 0xFF, vu >> 4, ((vu & 0xF) << 4) | (tu >> 8), tu & 0xFF, 0, 0])
            return type("M", (), {"arbitration_id": 0x10 + MOTOR_ID, "data": d})()

        def shutdown(self):
            pass
    bus = FakeBus()
else:
    import can
    bus = can.Bus(interface="socketcan", channel=a.iface)


def poll():
    if a.simulate:
        bus.send(None)
    else:
        bus.send(can.Message(arbitration_id=MOTOR_ID, data=FD, is_extended_id=False))
    end = now() + 0.05
    while now() < end:
        m = bus.recv(0.02)
        note_foreign(m, MOTOR_ID)
        if m and m.arbitration_id == 0x10 + MOTOR_ID and len(m.data) == 8:
            return decode_feedback(m.arbitration_id, m.data, LIMITS)
        if a.simulate:
            break
    return None


os.makedirs(a.log_dir, exist_ok=True)
stamp = time.strftime("%Y%m%d_%H%M%S") + f"_id{MOTOR_ID}" + ("_sim" if a.simulate else "") + (f"_{a.tag}" if a.tag else "")
base = os.path.join(a.log_dir, stamp + "_range")
fs = open(base + "_samples.csv", "w", newline="")
fm = open(base + "_marks.csv", "w", newline="")
ws, wm = csv.writer(fs), csv.writer(fm)
ws.writerow(["t_s", "p_rad", "p_deg_raw", "v_rad_s", "tau_Nm", "error_code", "p_raw_code"])
wm.writerow(["t_s", "kind", "p_rad", "p_deg_raw", "note"])
print(f"logging to {base}_*.csv|json   (press: u=upper l=lower n=note q=finish; no Enter needed)")

fd = sys.stdin.fileno() if sys.stdin.isatty() else None
old_tty = termios.tcgetattr(fd) if fd is not None else None
if fd is not None:
    tty.setcbreak(fd, termios.TCSADRAIN)

lo = hi = None
raw_lo = raw_hi = None
last = None
n = miss = 0
marks = []
t0 = now()
period = 1.0 / a.hz
try:
    while now() - t0 < a.duration:
        tick = now()
        fb = poll()
        if fb is None:
            miss += 1
            if miss >= 20:
                print("no feedback x20; stopping")
                break
        else:
            miss = 0
            n += 1
            p = fb.position
            last = p
            lo = p if lo is None else min(lo, p)
            hi = p if hi is None else max(hi, p)
            code = int(round((p + PMAX) / (2 * PMAX) * 65535))
            raw_lo = code if raw_lo is None else min(raw_lo, code)
            raw_hi = code if raw_hi is None else max(raw_hi, code)
            ws.writerow([f"{now() - t0:.3f}", f"{p:.5f}", f"{math.degrees(p):.3f}", f"{fb.velocity:+.3f}",
                         f"{fb.torque:+.3f}", fb.error_code, code])
            fs.flush()
            if n % int(a.hz) == 0:
                print(f"t={now() - t0:6.1f}s  raw={code:5d}  p={p:+.4f} rad ({math.degrees(p):+7.2f} deg raw)  "
                      f"min={lo:+.4f}  max={hi:+.4f}  span={math.degrees(hi - lo):.2f} deg"
                      + ("  [scale assumed]" if SCALE_ASSUMED else ""))
        if fd is not None and select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1).lower()
            if key == "q":
                break
            if key in ("u", "l", "n") and last is not None:
                note = ""
                if key == "n":
                    termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
                    note = input("\nnote: ").strip()
                    tty.setcbreak(fd, termios.TCSADRAIN)
                kind = {"u": "UPPER", "l": "LOWER", "n": "NOTE"}[key]
                wm.writerow([f"{now() - t0:.3f}", kind, f"{last:.5f}", f"{math.degrees(last):.3f}", note])
                fm.flush()
                marks.append((kind, last, note))
                print(f"  >>> marked {kind} at p={last:+.4f} rad ({math.degrees(last):+.2f} deg raw)")
        if a.simulate:
            time.sleep(0.01)
        else:
            time.sleep(max(0.0, tick + period - now()))
except KeyboardInterrupt:
    print("\nCtrl+C")
finally:
    if fd is not None:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
    fs.close()
    fm.close()
    bus.shutdown()
    summary = {
        "motor_id": MOTOR_ID, "ranges": RANGES, "scale_assumed": SCALE_ASSUMED,
        "min_raw_code": raw_lo, "max_raw_code": raw_hi,
        "category": "MOCK/simulated (not hardware)" if a.simulate else "manual bench, motor not energized (FD only), not ROS 2",
        "note": "raw MIT feedback position; zero offset UNKNOWN; not calibrated joint angles",
        "samples": n, "hz": a.hz,
        "min_p_rad": lo, "max_p_rad": hi,
        "min_p_deg_raw": None if lo is None else math.degrees(lo),
        "max_p_deg_raw": None if hi is None else math.degrees(hi),
        "span_deg": None if lo is None else math.degrees(hi - lo),
        "marks": [{"kind": k, "p_rad": p, "note": nt} for k, p, nt in marks],
    }
    with open(base + "_summary.json", "w") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2, ensure_ascii=False))
