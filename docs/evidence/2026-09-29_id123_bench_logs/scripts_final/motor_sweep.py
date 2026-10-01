#!/usr/bin/env python3
"""Motor (--motor-id, default 6): slow back-and-forth sweep L->U->L (...) to observe the resistance zone in BOTH directions.
Operator-run. Default = DRY RUN.

Control: MIT position tracking with a slowly moving set-point p_des (v_des feed-forward):
  tau = Kp*(p_des - p) + Kd*(v_des - v)
The set-point advances at --speed rad/s but never leads the joint by more than lead_max = max_torque/Kp,
so torque is capped at ~max_torque and it rises smoothly while the joint is held back by resistance,
then drops when the joint breaks free (the spring releases; overshoot is bounded by the lead).
At each end (soft limit) the set-point stops at the current position (torque -> ~0), dwells --dwell s,
then moves the other way (torque builds up in the reverse direction).
Direction convention (from operator, bench 2026-09-29): '+' = retract = UPPER end (U), '-' = extend = LOWER end (L).
Stops (hold position with Kp/Kd for 1 s, then FD): key q / Ctrl+C, |v|>max-v, |feedback torque|>1.5*max-torque,
error_code != 0, stall at the torque cap for --stall-s, position outside soft limits +-0.10 rad.
No feedback x5 -> FD immediately (cannot hold).  Soft limits default to today's hand-measured range minus margin:
  measured L=-1.069 U=+0.337 rad -> p-lo=-1.02, p-hi=+0.29.  Zero offset may change after power-cycle: RE-MEASURE.
Logs (flushed): <stamp>_sweep_frames.csv, _passes.csv, _bins.csv, _meta.json.  --simulate = offline mock only.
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
from motor_common import add_motor_args, confirm_go, id_sanity, note_foreign, resolve_motor  # noqa: E402
from can_control.mit_codec import (MITCommand, SpecialCommand, decode_feedback,
                                   float_to_uint, pack_control, pack_special_command, uint_to_float)

HZ = 50.0

ap = argparse.ArgumentParser()
add_motor_args(ap)
ap.add_argument("--cycles", type=int, default=2, help="one cycle = one pass up + one pass down")
ap.add_argument("--first", choices=("up", "down"), default="up")
ap.add_argument("--oneway", action="store_true", help="only the first pass (default L->U), then stop")
ap.add_argument("--p-lo", type=float, default=None, help="soft limit (rad); ID 6 default -1.02; REQUIRED for other motors")
ap.add_argument("--p-hi", type=float, default=None, help="soft limit (rad); ID 6 default +0.29; REQUIRED for other motors")
ap.add_argument("--speed", type=float, default=0.06, help="set-point speed rad/s (0.06 = 3.4 deg/s)")
ap.add_argument("--ramp-rate", type=float, default=0.3,
                help="torque build-up rate (Nm/s) once the joint is held back (lead > --lead-free)")
ap.add_argument("--no-slow-ramp", action="store_true",
                help="keep advancing the set-point at --speed even while held back (no slow torque build-up): smoother, faster breakaway")
ap.add_argument("--lead-free", type=float, default=0.06, help="lead (rad) below which the joint counts as moving freely")
ap.add_argument("--span-deg", type=float, default=None,
                help="each pass covers only this many degrees from where it starts (clipped to the soft limits)")
ap.add_argument("--slow-zone", type=float, default=0.0,
                help="rad: the set-point slows linearly (down to 15%% speed) over the last slow-zone before the target; 0 = off")
ap.add_argument("--fric-ff", type=float, default=0.0,
                help="constant feed-forward torque (Nm) in the direction of motion to cancel friction / reduce stick-slip")
ap.add_argument("--kp", type=float, default=20.0)
ap.add_argument("--kd", type=float, default=1.0)
ap.add_argument("--max-torque", type=float, default=4.0, help="torque cap via lead limit = max_torque/kp")
ap.add_argument("--max-v", type=float, default=1.5)
ap.add_argument("--stall-s", type=float, default=3.0)
ap.add_argument("--dwell", type=float, default=1.0)
ap.add_argument("--iface", default="can0")
ap.add_argument("--tag", default="")
ap.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
ap.add_argument("--send", action="store_true", help="really transmit on CAN")
ap.add_argument("--simulate", action="store_true", help="offline mock, no CAN")
ap.add_argument("--sim-p0", type=float, default=-1.05, help="mock start position")
a = ap.parse_args()
MOTOR_ID, LIMITS, RANGES = resolve_motor(a)
PMAX, VMAX, TMAX = RANGES["p"], RANGES["v"], RANGES["tff"]
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)
if a.p_lo is None or a.p_hi is None:
    if MOTOR_ID == 6 and a.p_lo is None and a.p_hi is None:
        a.p_lo, a.p_hi = -1.02, 0.29  # ID 6 hand-measured range [-1.0627, +0.3175] minus margin (2026-09-29 evidence)
    else:
        sys.exit("refuse: give both --p-lo and --p-hi (hand-measured range of THIS motor minus a margin)")

if (not 1 <= a.cycles <= 5 or a.speed > 1.0 or a.speed <= 0 or a.kp > 30 or a.kp < 5 or not 0.5 <= a.kd <= 2
        or a.max_torque > 6 or a.ramp_rate > 1.0 or a.ramp_rate <= 0 or a.max_v > 3
        or not 0 <= a.slow_zone <= 1.0 or not 0 <= a.fric_ff <= 1.0 or (a.span_deg is not None and not 1 <= a.span_deg <= 90) or a.p_lo >= a.p_hi or a.p_lo < -PMAX + 0.05 or a.p_hi > PMAX - 0.05):
    sys.exit("refuse: cycles 1-5, 0<speed<=1.0, 5<=kp<=30, 0.5<=kd<=2, max-torque<=6, max-v<=3, "
             "p-lo<p-hi within [-1.5, 0.5]")
lead_max = a.max_torque / a.kp
dirs = [(+1 if a.first == "up" else -1) * (1 if i % 2 == 0 else -1) for i in range(2 * a.cycles)]
if a.oneway:
    dirs = dirs[:1]
n_passes = len(dirs)


def frame(p_des, v_des, tff=0.0):
    return pack_control(MITCommand(p=p_des, v=v_des, kp=a.kp, kd=a.kd, tff=tff), MOTOR_ID, LIMITS)


if not a.send and not a.simulate:
    span = a.p_hi - a.p_lo
    print(f"DRY RUN (no CAN). {n_passes} passes ({' '.join('U' if d > 0 else 'L' for d in dirs)} = target end), "
          f"soft limits [{a.p_lo:+.3f}, {a.p_hi:+.3f}] rad, speed {a.speed} rad/s ({math.degrees(a.speed):.1f} deg/s) "
          f"-> ~{span / a.speed:.0f} s per pass")
    print(f"Kp={a.kp} Kd={a.kd}, torque cap ~{a.max_torque} Nm (lead <= {lead_max:.3f} rad = {math.degrees(lead_max):.1f} deg); "
          f"when held back (lead > {a.lead_free} rad) torque builds at {a.ramp_rate} Nm/s; fric-ff {a.fric_ff} Nm; "
          f"span {a.span_deg if a.span_deg else 'full'} deg")
    print("FC   :", FC.hex(" ").upper())
    print("hold :", frame(0.0, 0.0).hex(" ").upper(), "(p_des=0 example)")
    print("FD   :", FD.hex(" ").upper())
    print(f"logs -> {a.log_dir}")
    sys.exit(0)

T = [0.0]


def now():
    return T[0] if a.simulate else time.time()


class FakeBus:
    """Mock joint with position-dependent resistance (NOT hardware data)."""

    def __init__(self):
        self.p, self.v, self.tau, self.on = a.sim_p0, 0.0, 0.0, False
        self.J, self.b = 0.02, 0.4

    def load(self, p, d):  # resisting torque magnitude in direction d
        base = 0.4 + (0.3 if d > 0 else 0.1)
        zone = 2.3 * max(0.0, 1 - abs(p + 0.66) / 0.15) if d > 0 else 1.0 * max(0.0, 1 - abs(p + 0.66) / 0.15)
        return base + zone

    def send(self, data):
        if data == FD:
            self.on, self.tau = False, 0.0
        elif data == FC:
            self.on = True
        elif self.on:
            pu = (data[0] << 8) | data[1]
            vu = (data[2] << 4) | (data[3] >> 4)
            ku = ((data[3] & 0xF) << 8) | data[4]
            du = (data[5] << 4) | (data[6] >> 4)
            tu = ((data[6] & 0xF) << 8) | data[7]
            self.cmd = (uint_to_float(pu, -PMAX, PMAX, 16), uint_to_float(vu, -VMAX, VMAX, 12),
                        uint_to_float(ku, 0, 500, 12), uint_to_float(du, 0, 5, 12), uint_to_float(tu, -TMAX, TMAX, 12))

    def recv(self, timeout=0):
        T[0] += 1.0 / HZ
        for _ in range(4):
            dt = 1.0 / HZ / 4
            if self.on and hasattr(self, "cmd"):
                pd, vd, kp, kd, tf = self.cmd
                self.tau = kp * (pd - self.p) + kd * (vd - self.v) + tf
            else:
                self.tau = 0.0
            d = 1 if self.tau > 0 else -1
            fr = self.load(self.p, d)
            if abs(self.v) < 1e-3 and abs(self.tau) <= fr:
                self.v = 0.0
                continue
            net = self.tau - d * fr - self.b * self.v
            self.v += net / self.J * dt
            self.p += self.v * dt
        pu = float_to_uint(self.p, -PMAX, PMAX, 16)
        vu = float_to_uint(self.v, -VMAX, VMAX, 12)
        tu = float_to_uint(max(-0.98 * TMAX, min(0.98 * TMAX, self.tau)), -TMAX, TMAX, 12)
        data = bytes([MOTOR_ID, pu >> 8, pu & 0xFF, vu >> 4, ((vu & 0xF) << 4) | (tu >> 8), tu & 0xFF, 0, 0])
        return type("M", (), {"arbitration_id": 0x10 + MOTOR_ID, "data": data})()

    def shutdown(self):
        pass


if a.simulate:
    bus = FakeBus()
else:
    import can
    bus = can.Bus(interface="socketcan", channel=a.iface)


def tx(data):
    assert len(data) == 8
    if a.simulate:
        bus.send(bytes(data))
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
base = os.path.join(a.log_dir, stamp + "_sweep")
f_fr, f_pa = open(base + "_frames.csv", "w", newline=""), open(base + "_passes.csv", "w", newline="")
w_fr, w_pa = csv.writer(f_fr), csv.writer(f_pa)
w_fr.writerow(["pass", "dir", "t_s", "p_des_rad", "p_rad", "v_rad_s", "tau_Nm", "load_Nm_in_dir", "lead_rad", "error_code"])
w_pa.writerow(["pass", "dir", "end_reason", "p_start", "p_end", "dur_s", "peak_load_Nm", "peak_load_at_p", "moving_mean_load_Nm"])
with open(base + "_meta.json", "w") as f:
    json.dump({"args": vars(a), "motor_id": MOTOR_ID, "ranges": RANGES, "started": time.strftime("%Y-%m-%d %H:%M:%S"),
               "category": "MOCK (not hardware)" if a.simulate else "manual bench (not ROS 2), motor energized in MIT mode",
               "note": "raw MIT feedback position; zero offset UNKNOWN; load = dir*tau (torque needed in the direction of motion)"},
              f, indent=2)
print(f"logging to {base}_*.csv|json")

fd = sys.stdin.fileno() if (sys.stdin.isatty() and not a.simulate) else None
old_tty = termios.tcgetattr(fd) if fd is not None else None
BIN = 0.05
bins = {1: {}, -1: {}}
abort = None


def key_pressed():
    if fd is not None and select.select([sys.stdin], [], [], 0)[0]:
        return sys.stdin.read(1).lower() == "q"
    return False


def run_pass(idx, d, p_start):
    """Returns (end_reason, p_end); sets global abort on emergency stop."""
    global abort
    target = a.p_hi if d > 0 else a.p_lo
    if a.span_deg is not None:
        tgt = p_start + d * math.radians(a.span_deg)
        target = min(target, tgt) if d > 0 else max(target, tgt)
        print(f"  pass {idx}: target p={target:+.4f} rad ({math.degrees(target - p_start):+.1f} deg from start)")
    p_des = p_start
    t0 = now()
    reason = "reached limit"
    loads, moving_loads = [], []
    peak, peak_p = -1e9, p_start
    stall_t = 0.0
    settled = 0.0
    miss = 0
    last_p = p_start
    last_v = 0.0
    i = 0
    while True:
        t = now() - t0
        # advance set-point, never leading by more than lead_max, never beyond target
        held = (not a.no_slow_ramp) and d * (p_des - last_p) >= a.lead_free and abs(last_v) < 0.03  # held back AND not moving
        adv = a.ramp_rate / a.kp if held else a.speed  # slow torque build-up only while held back
        if a.slow_zone > 0:  # decelerate the set-point near the target (smooth stop at the ends)
            adv *= max(0.15, min(1.0, d * (target - p_des) / a.slow_zone))
        nominal = p_des + d * adv / HZ
        p_des = nominal if d * (nominal - last_p) <= lead_max else last_p + d * lead_max
        if d * (p_des - target) > 0:
            p_des = target
        v_des = d * adv if abs(p_des - target) > 1e-9 and d * (nominal - last_p) <= lead_max else 0.0
        tx(frame(p_des, v_des, d * a.fric_ff))
        fb = read_fb(1.0 / HZ)
        if fb is None:
            miss += 1
            if miss >= 5:
                abort = "no feedback x5"
                return "no feedback", last_p
        else:
            miss = 0
            p, v, tau = fb.position, fb.velocity, fb.torque
            last_p, last_v = p, v
            load = d * tau
            w_fr.writerow([idx, d, f"{t:.3f}", f"{p_des:.5f}", f"{p:.5f}", f"{v:+.3f}", f"{tau:+.3f}", f"{load:+.3f}",
                           f"{p_des - p:+.4f}", fb.error_code])
            f_fr.flush()
            if i % 12 == 0:
                print(f"  pass {idx} t={t:5.1f}s p={p:+.4f} p_des={p_des:+.4f} lead={p_des - p:+.3f} "
                      f"tau={tau:+.2f} v={v:+.2f}")
            loads.append(load)
            if load > peak:
                peak, peak_p = load, p
            if abs(v) > 0.03 and d * v > 0:
                moving_loads.append(load)
                b = round(p / BIN)
                bins[d].setdefault(b, []).append(load)
            if fb.error_code != 0:
                abort = f"error_code {fb.error_code}"
            elif abs(v) > a.max_v:
                abort = f"speed {v:+.2f} rad/s > max-v"
            elif abs(tau) > 1.5 * a.max_torque:
                abort = f"torque {tau:+.2f} Nm > 1.5*max"
            elif not (a.p_lo - 0.10 <= p <= a.p_hi + 0.10):
                abort = f"position {p:+.3f} outside soft limits +-0.10"
            elif key_pressed():
                abort = "operator key q"
            if abort:
                return "ABORT: " + abort, p
            at_cap = abs(p_des - p) >= lead_max - 1e-4 and abs(v) < 0.02
            stall_t = stall_t + 1.0 / HZ if at_cap else 0.0
            if stall_t >= a.stall_s:
                abort = f"stall at torque cap ({a.max_torque} Nm) for {a.stall_s}s at p={p:+.3f}"
                return "ABORT: " + abort, p
            if abs(p_des - target) < 1e-9:
                settled = settled + 1.0 / HZ if abs(v) < 0.02 else 0.0
                near = abs(p - target) < 0.06  # friction dead-zone at the end is ~ friction/Kp (<0.06 rad)
                if abs(p - target) < 0.02 or (near and settled >= 0.5):
                    break
                if not near and settled >= a.stall_s:
                    abort = f"stalled {math.degrees(abs(p - target)):.1f} deg short of target at p={p:+.3f} (torque ~{tau:+.2f} Nm)"
                    return "ABORT: " + abort, p
            if t > 240:
                abort = "pass timeout 240 s"
                return "ABORT: " + abort, p
        if not a.simulate:
            time.sleep(max(0.0, t0 + (i + 1) / HZ - now()))
        else:
            pass
        i += 1
    mean_mov = sum(moving_loads) / len(moving_loads) if moving_loads else float("nan")
    w_pa.writerow([idx, d, reason, f"{p_start:.4f}", f"{last_p:.4f}", f"{now() - t0:.2f}", f"{peak:.2f}",
                   f"{peak_p:.4f}", f"{mean_mov:.2f}"])
    f_pa.flush()
    print(f"[pass {idx}/{n_passes} {'->U' if d > 0 else '->L'}] {reason}: p {p_start:+.3f} -> {last_p:+.3f}, "
          f"{now() - t0:.1f}s, peak load {peak:.2f} Nm at p={peak_p:+.3f}, moving mean {mean_mov:.2f} Nm")
    return reason, last_p


def hold(seconds, p_hold):
    for _ in range(int(seconds * HZ)):
        tx(frame(p_hold, 0.0))
        fb = read_fb(1.0 / HZ)
        if fb is not None:
            p_hold_now = fb.position
            w_fr.writerow(["hold", 0, "", f"{p_hold:.5f}", f"{p_hold_now:.5f}", f"{fb.velocity:+.3f}", f"{fb.torque:+.3f}", "", "", fb.error_code])
        if not a.simulate:
            time.sleep(1.0 / HZ)


try:
    if fd is not None:
        input(f"Soft limits [{a.p_lo:+.3f},{a.p_hi:+.3f}] rad. Leg near the '{'L' if a.first == 'up' else 'U'}' end and SUPPORTED, "
              "hand on E-stop. Press Enter to read position: ")
    ok_id, msg_id = id_sanity(lambda: tx(FD), read_fb)
    print(msg_id)
    if not ok_id:
        sys.exit("refuse: " + msg_id)
    tx(FD)
    fb = read_fb(0.5)
    if fb is None:
        sys.exit(f"no feedback from ID {MOTOR_ID}; abort (nothing else sent)")
    p0 = fb.position
    print(f"current p0 = {p0:+.4f} rad ({math.degrees(p0):+.2f} deg raw), error_code={fb.error_code}")
    if fb.error_code != 0 or not (a.p_lo - 0.05 <= p0 <= a.p_hi + 0.05):
        sys.exit("error_code != 0 or p0 outside soft limits (+-0.05): reposition the leg / re-measure limits; nothing sent")
    if fd is not None:
        if not confirm_go(MOTOR_ID, "Sweep (q during the run = hold + stop)."):
            sys.exit("cancelled")
        tty.setcbreak(fd, termios.TCSADRAIN)
    tx(FD)
    fb = read_fb(0.5)  # re-read the start position AFTER the operator confirmed (the joint may have been moved meanwhile)
    if fb is None:
        sys.exit(f"no feedback from ID {MOTOR_ID}; abort (nothing else sent)")
    if abs(fb.position - p0) > 0.01:
        print(f"NOTE: the joint moved {math.degrees(fb.position - p0):+.2f} deg since the first reading; using the new start")
    p0 = fb.position
    if fb.error_code != 0 or not (a.p_lo - 0.05 <= p0 <= a.p_hi + 0.05):
        sys.exit("error_code != 0 or the new start is outside the soft limits (+-0.05); nothing sent")
    tx(FC)
    p_cur = p0
    for idx, d in enumerate(dirs, 1):
        reason, p_cur = run_pass(idx, d, p_cur)
        if abort:
            print("!!", abort)
            break
        hold(a.dwell, p_cur)
except KeyboardInterrupt:
    abort = abort or "Ctrl+C"
    print("\nCtrl+C: holding position 1 s, then FD")
finally:
    if abort:
        try:
            hold(1.0, p_cur if "p_cur" in dir() else 0.0)
        except Exception:  # noqa: BLE001
            pass
    try:
        tx(FD)
        print("FD sent (motor mode exit) - support the leg")
    except Exception as exc:  # noqa: BLE001
        print("FD failed:", exc)
    if fd is not None:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_tty)
    f_fr.close()
    f_pa.close()
    bus.shutdown()

# bins: moving-only load (dir*tau) per 0.05 rad, by direction of motion
with open(base + "_bins.csv", "w", newline="") as fb_:
    w = csv.writer(fb_)
    w.writerow(["p_center_rad", "up_mean_Nm", "up_max_Nm", "up_n", "down_mean_Nm", "down_max_Nm", "down_n"])
    keys = sorted(set(bins[1]) | set(bins[-1]))
    print("\n=== load torque needed in the direction of motion (moving samples only), by position ===")
    print("  p(rad)   UP mean/max (n)      DOWN mean/max (n)")
    for b in keys:
        row = [f"{b * BIN:+.2f}"]
        cells = []
        for d in (1, -1):
            v = bins[d].get(b, [])
            row += [f"{sum(v) / len(v):.2f}", f"{max(v):.2f}", len(v)] if v else ["", "", 0]
            cells.append(f"{sum(v) / len(v):5.2f}/{max(v):5.2f} ({len(v):3d})" if v else "        -         ")
        w.writerow(row)
        print(f" {b * BIN:+6.2f}   {cells[0]}   {cells[1]}")
print(("MOCK" if a.simulate else "manual bench") + f"; files: {base}_frames.csv, _passes.csv, _bins.csv, _meta.json")
