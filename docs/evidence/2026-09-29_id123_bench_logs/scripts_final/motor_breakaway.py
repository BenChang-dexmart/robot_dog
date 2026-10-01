#!/usr/bin/env python3
"""Motor (--motor-id, default 6): repeated breakaway-torque measurement, logged to files. Operator-run. Default = DRY RUN.

Pure torque mode: Kp=0, v_des=0, Kd=small damping, tau_ff ramps slowly in the chosen direction.
tau ~= tau_ff - Kd*v  (MIT v7 p.9). The commanded tau_ff at which the joint starts to move is the
breakaway torque at this angle.  Each trial stops (tau_ff -> 0, 0.5 s, FD) when:
  * travel >= --move-deg ("through"), * tau_ff reaches --max-torque, * error_code != 0,
  * no feedback x5, * --max-deg travel, * Ctrl+C / any exception.
Between trials the motor is in FD (not energized): YOU reset the leg to the start point, then Enter.
Logs (flushed every row, in --log-dir): <stamp>_frames.csv, <stamp>_summary.csv, <stamp>_meta.json.
CAUTION: MIT-protocol torque may be motor-side or output-side - UNKNOWN; calibrate with a hand gauge.
Ranges: ID 6 preflight (p +-3.2 rad, tff +-60 Nm). Joint direction/limits UNKNOWN.
--simulate = offline mock (no CAN, virtual clock) ONLY to test logging/statistics; not hardware data.
"""
import argparse
import csv
import json
import math
import os
import statistics
import sys
import time

sys.path.insert(0, "/home/ben.chang@dexmart.local/桌面/Dexmart/中研院機器狗")
from motor_common import add_motor_args, id_sanity, note_foreign, resolve_motor  # noqa: E402
from can_control.mit_codec import (MITCommand, SpecialCommand,
                                   decode_feedback, float_to_uint, pack_control,
                                   pack_special_command, uint_to_float)

HZ = 50.0

ap = argparse.ArgumentParser()
add_motor_args(ap)
ap.add_argument("--repeats", type=int, default=5)
ap.add_argument("--dir", type=int, choices=(1, -1), default=1, help="+1 = the '+' direction (= retract)")
ap.add_argument("--rate", type=float, default=0.5, help="torque ramp rate, Nm/s")
ap.add_argument("--max-torque", type=float, default=4.0, help="stop when commanded tau_ff reaches this (Nm)")
ap.add_argument("--kd", type=float, default=0.5, help="damping; limits speed after breakaway")
ap.add_argument("--move-deg", type=float, default=4.0, help="travel that counts as 'through'")
ap.add_argument("--max-deg", type=float, default=15.0)
ap.add_argument("--max-v", type=float, default=1.0,
                help="stop (tau_ff->0, damping brakes) when |velocity| reaches this rad/s: joint broke free")
ap.add_argument("--iface", default="can0")
ap.add_argument("--tag", default="", help="note added to file names and meta")
ap.add_argument("--start-p", type=float, default=None,
                help="require p0 within --start-tol of this (rad); otherwise ask to reset the leg again")
ap.add_argument("--start-tol", type=float, default=0.01)
ap.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
ap.add_argument("--verbose", action="store_true", help="also print every frame to the terminal")
ap.add_argument("--send", action="store_true", help="really transmit on CAN")
ap.add_argument("--simulate", action="store_true", help="offline mock, no CAN")
a = ap.parse_args()
MOTOR_ID, LIMITS, RANGES = resolve_motor(a)
PMAX, VMAX, TMAX = RANGES["p"], RANGES["v"], RANGES["tff"]
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)

if (a.rate > 1.0 or a.max_torque > 6.0 or a.kd > 2 or a.kd < 0.2 or a.max_deg > 30
        or a.move_deg > a.max_deg or not 1 <= a.repeats <= 10):
    sys.exit("refuse: rate<=1.0, max-torque<=6.0, 0.2<=kd<=2, max-deg<=30, move-deg<=max-deg, 1<=repeats<=10")


def frame(tff):
    return pack_control(MITCommand(p=0.0, v=0.0, kp=0.0, kd=a.kd, tff=tff), MOTOR_ID, LIMITS)


def tff_at(t):
    return a.dir * min(a.max_torque, a.rate * t)


t_full = a.max_torque / a.rate
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)

if not a.send and not a.simulate:
    print(f"DRY RUN (no CAN). {a.repeats} trials, dir={a.dir:+d}, ramp {a.rate} Nm/s to {a.max_torque} Nm "
          f"({t_full:.1f} s), kd={a.kd}; 'through' at {a.move_deg} deg (hard limit {a.max_deg} deg)")
    print("FC   :", FC.hex(" ").upper())
    for t in (0.0, t_full / 2, t_full):
        print(f"t={t:4.1f}s tff={tff_at(t):+.2f} Nm ->", frame(tff_at(t)).hex(" ").upper())
    print("stop :", frame(0.0).hex(" ").upper())
    print("FD   :", FD.hex(" ").upper())
    print(f"logs would go to: {a.log_dir}")
    sys.exit(0)

CLOCK = [0.0]


def now():
    return CLOCK[0] if a.simulate else time.time()


class FakeBus:
    """Mock joint: stuck until tau >= breakaway, then moves. Not hardware data."""

    def __init__(self):
        self.p = 0.4
        self.tau_cmd = 0.0
        self.trial = 0
        self.breakaway = 2.0
        self.pending = None
        self.lp = 0.4

    def send(self, msg):
        d = bytes(msg.data)
        if d in (FD, FC):
            if d == FD:
                self.tau_cmd = 0.0
            return
        tff_raw = ((d[6] & 0x0F) << 8) | d[7]
        self.tau_cmd = uint_to_float(tff_raw, -TMAX, TMAX, 12)

    def recv(self, timeout=0):
        CLOCK[0] += 1.0 / HZ
        tau = self.tau_cmd
        if abs(tau) > self.breakaway:
            self.p += math.copysign(min(1.0, abs(tau) - self.breakaway), tau) / HZ
        pu = float_to_uint(self.p, -PMAX, PMAX, 16)
        vu = float_to_uint((self.p - self.lp) * HZ, -VMAX, VMAX, 12)
        self.lp = self.p
        tu = float_to_uint(tau, -TMAX, TMAX, 12)
        data = bytes([MOTOR_ID, pu >> 8, pu & 0xFF, vu >> 4, ((vu & 0xF) << 4) | (tu >> 8), tu & 0xFF, 0, 0])
        return type("M", (), {"arbitration_id": 0x10 + MOTOR_ID, "data": data})()

    def shutdown(self):
        pass

    def reset_leg(self, k):
        self.p = 0.4
        self.tau_cmd = 0.0
        self.breakaway = 2.0 + 0.1 * k


if a.simulate:
    bus = FakeBus()
else:
    import can
    bus = can.Bus(interface="socketcan", channel=a.iface)


def tx(data):
    assert len(data) == 8
    if a.simulate:
        bus.send(type("M", (), {"data": data})())
    else:
        bus.send(can.Message(arbitration_id=MOTOR_ID, data=data, is_extended_id=False))


def read_fb(timeout):
    end = now() + timeout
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
f_frames = open(os.path.join(a.log_dir, f"{stamp}_frames.csv"), "w", newline="")
f_sum = open(os.path.join(a.log_dir, f"{stamp}_summary.csv"), "w", newline="")
w_frames = csv.writer(f_frames)
w_sum = csv.writer(f_sum)
w_frames.writerow(["trial", "frame", "t_s", "tff_cmd_Nm", "fb_tau_Nm", "fb_p_rad", "travel_deg", "fb_v_rad_s", "error_code"])
w_sum.writerow(["trial", "p0_rad", "stop_reason", "first_move_tff_Nm", "first_move_t_s", "through_tff_Nm",
                "max_fb_tau_Nm", "max_travel_deg"])
with open(os.path.join(a.log_dir, f"{stamp}_meta.json"), "w") as fm:
    json.dump({"args": vars(a), "motor_id": MOTOR_ID, "ranges": RANGES,
               "started": time.strftime("%Y-%m-%d %H:%M:%S"),
               "category": "MOCK/simulated (not hardware)" if a.simulate else "manual bench (not ROS 2)"}, fm, indent=2)
print(f"logging to {a.log_dir}/{stamp}_*.csv|json")


def run_trial(k):
    if not a.simulate:
        ans = input(f"[trial {k}/{a.repeats}] Reset leg to the SAME start point, hand on E-stop, leg supported. "
                    f"Target = MOTOR {MOTOR_ID}. Type 'go {MOTOR_ID}' (anything else = finish): ").strip()
        if ans != f"go {MOTOR_ID}":
            return "quit"
    if k == 1:
        ok_id, msg_id = id_sanity(lambda: tx(FD), read_fb)
        print(msg_id)
        if not ok_id:
            sys.exit("refuse: " + msg_id)
    tx(FD)
    fb = read_fb(0.5)
    if fb is None:
        print(f"no feedback from ID {MOTOR_ID}; trial skipped (nothing else sent)")
        return None
    p0 = fb.position
    print(f"[trial {k}/{a.repeats}] p0 = {p0:.4f} rad (read AFTER reset), error_code={fb.error_code}")
    if fb.error_code != 0 or abs(p0) + math.radians(a.max_deg) >= PMAX - 0.05:
        print("error_code != 0 or p0 too close to the +-PMAX range; trial skipped")
        return None
    if a.start_p is not None and abs(p0 - a.start_p) > a.start_tol:
        print(f"p0={p0:.4f} is not within {a.start_tol} rad of --start-p {a.start_p}; reset the leg and try again")
        return "retry"
    tx(FC)
    t0 = now()
    miss = 0
    reason = "max torque reached"
    first = None
    through = None
    max_tau = 0.0
    max_travel = 0.0
    i = 0
    while True:
        t = now() - t0
        cmd = tff_at(t)
        tx(frame(cmd))
        fb = read_fb(1.0 / HZ)
        if fb is None:
            miss += 1
            if miss >= 5:
                reason = "no feedback x5"
                break
        else:
            miss = 0
            travel = math.degrees(fb.position - p0) * a.dir
            w_frames.writerow([k, i, f"{t:.3f}", f"{cmd:+.3f}", f"{fb.torque:+.3f}", f"{fb.position:.5f}",
                               f"{travel:+.3f}", f"{fb.velocity:+.3f}", fb.error_code])
            f_frames.flush()
            if a.verbose:
                print(f"{i:3d} t={t:5.2f} tff={cmd:+.2f} tau={fb.torque:+.2f} travel={travel:+6.2f}deg v={fb.velocity:+.2f}")
            max_tau = max(max_tau, abs(fb.torque))
            max_travel = max(max_travel, travel)
            if first is None and travel >= 0.5:
                first = (cmd, t)
            if fb.error_code != 0:
                reason = f"error_code {fb.error_code}"
                break
            if abs(fb.velocity) >= a.max_v:
                reason = "speed limit (broke free)"
                through = cmd
                break
            if travel >= a.move_deg:
                reason = "moved through"
                through = cmd
                break
            if abs(travel) >= a.max_deg:
                reason = "max-deg"
                break
        if t >= t_full + 0.5:
            break
        if not a.simulate:
            time.sleep(max(0.0, t0 + (i + 1) / HZ - now()))
        i += 1
    for _ in range(int(0.5 * HZ)):
        tx(frame(0.0))
        read_fb(1.0 / HZ)
        if not a.simulate:
            time.sleep(1.0 / HZ)
    tx(FD)
    row = [k, f"{p0:.5f}", reason, "" if first is None else f"{abs(first[0]):.2f}",
           "" if first is None else f"{first[1]:.2f}", "" if through is None else f"{abs(through):.2f}",
           f"{max_tau:.2f}", f"{max_travel:.2f}"]
    w_sum.writerow(row)
    f_sum.flush()
    print(f"[trial {k}] {reason}: first_move_tff={row[3] or '-'} Nm, through_tff={row[5] or '-'} Nm, "
          f"max_travel={max_travel:.2f} deg")
    return row


rows = []
try:
    k, attempts = 1, 0
    while k <= a.repeats and attempts < a.repeats + 10:
        attempts += 1
        if a.simulate:
            bus.reset_leg(k)
        r = run_trial(k)
        if r == "quit":
            break
        if r == "retry":
            continue
        if r:
            rows.append(r)
        k += 1
finally:
    try:
        tx(FD)
        print("FD sent (motor mode exit)")
    except Exception as exc:  # noqa: BLE001
        print("FD failed:", exc)
    f_frames.close()
    f_sum.close()
    bus.shutdown()

print("\n=== SUMMARY (" + ("MOCK" if a.simulate else "manual bench") + ") ===")
for name, col in (("first_move_tff", 3), ("through_tff", 5)):
    vals = [float(r[col]) for r in rows if r[col] != ""]
    if vals:
        print(f"{name}: n={len(vals)}/{len(rows)} min={min(vals):.2f} max={max(vals):.2f} "
              f"mean={statistics.mean(vals):.2f} Nm")
    else:
        print(f"{name}: none reached in {len(rows)} trials")
print(f"files: {a.log_dir}/{stamp}_frames.csv, _summary.csv, _meta.json")
