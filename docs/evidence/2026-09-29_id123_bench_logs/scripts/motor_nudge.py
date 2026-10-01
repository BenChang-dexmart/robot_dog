#!/usr/bin/env python3
"""Small-amplitude nudge test for ONE motor on a shared bus. Operator-run. Default = DRY RUN.

Holds the current position, then moves the set-point smoothly (cosine profile) to +A, to -A, back to 0,
for each amplitude A in --amps (degrees, in the ASSUMED position scale), smallest first.
MIT position control: tau = Kp*(p_des - p) + Kd*(0 - v).  Direction of '+' is UNKNOWN for every new motor.
Scale caveat: p_des is computed from decoded feedback with the scale given by --par-07-23. If the drive's real
07-23 is SMALLER than assumed, the real motion and torque are proportionally smaller (safe side); if LARGER,
they are larger. With --par-07-23 0 the protocol default +-12.5 rad is assumed (ID 6 real value was 3.2).
The estimated peak torque = Kp*A_max(rad) is limited by --max-torque (refuses otherwise).
Stops (hold 1 s with Kp/Kd, then FD): |v|>max-v, |feedback torque| > 1.5*max-torque, error_code != 0,
travel > 2.5*A_max, no feedback x5 (FD at once), key q, Ctrl+C.  Motor must be the ONLY one you intend to move.
Logs (flushed): <stamp>_idN_nudge_frames.csv / _summary.csv / _meta.json.  --simulate = offline mock only.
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
from can_control.mit_codec import (MITCommand, SpecialCommand, decode_feedback, float_to_uint,  # noqa: E402
                                   pack_control, pack_special_command, uint_to_float)

HZ = 50.0
ap = argparse.ArgumentParser()
add_motor_args(ap)
ap.add_argument("--amps", default="0.5,1,2,3", help="amplitudes in degrees (assumed scale), comma separated, ascending")
ap.add_argument("--period", type=float, default=1.0, help="seconds for each 0->A move (A->-A takes 2x)")
ap.add_argument("--hold", type=float, default=0.3)
ap.add_argument("--kp", type=float, default=8.0)
ap.add_argument("--kd", type=float, default=0.6)
ap.add_argument("--max-torque", type=float, default=2.0, help="Nm; Kp*A_max(rad) must not exceed it")
ap.add_argument("--max-v", type=float, default=1.5)
ap.add_argument("--iface", default="can0")
ap.add_argument("--tag", default="")
ap.add_argument("--log-dir", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"))
ap.add_argument("--send", action="store_true", help="really transmit on CAN")
ap.add_argument("--simulate", action="store_true", help="offline mock, no CAN")
a = ap.parse_args()
MOTOR_ID, LIMITS, RANGES = resolve_motor(a)
PMAX, VMAX, TMAX = RANGES["p"], RANGES["v"], RANGES["tff"]
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)

try:
    amps = [float(x) for x in a.amps.split(",")]
except ValueError:
    sys.exit("refuse: --amps must be numbers")
if (not amps or amps != sorted(amps) or min(amps) <= 0 or max(amps) > 6 or not 0.5 <= a.period <= 3
        or not 0.5 <= a.kp <= 25 or not 0.2 <= a.kd <= 2 or a.max_torque > 3 or a.max_v > 3):
    sys.exit("refuse: amps ascending, 0<A<=6 deg; period 0.5-3 s; kp 0.5-25; kd 0.2-2; max-torque<=3; max-v<=3")
est = a.kp * math.radians(max(amps))
if est > a.max_torque:
    sys.exit(f"refuse: estimated peak torque Kp*A_max = {est:.2f} Nm > --max-torque {a.max_torque}. Lower --kp or --amps.")


def frame(p_des):
    return pack_control(MITCommand(p=p_des, v=0.0, kp=a.kp, kd=a.kd, tff=0.0), MOTOR_ID, LIMITS)


def half(t, T):  # 0..1 cosine ease
    return 0.5 * (1 - math.cos(math.pi * min(1.0, max(0.0, t / T))))


def profile(A):
    """Return list of (p_des_rel_rad) at 50 Hz for one amplitude: 0->+A->-A->0 with holds."""
    Ar, T, H = math.radians(A), a.period, a.hold
    pts = []
    for seg, (f0, f1, dur) in enumerate(((0, 1, T), (1, 1, H), (1, -1, 2 * T), (-1, -1, H), (-1, 0, T), (0, 0, H))):
        for i in range(int(dur * HZ)):
            pts.append(Ar * (f0 + (f1 - f0) * half(i / HZ, dur)))
    return pts


if not a.send and not a.simulate:
    tot = sum(len(profile(A)) for A in amps) / HZ
    print(f"DRY RUN (no CAN). motor {MOTOR_ID}: amplitudes {amps} deg (assumed scale +-{PMAX} rad), Kp={a.kp} Kd={a.kd}, "
          f"est. peak torque {est:.2f} Nm, ~{tot:.0f} s total")
    print("FC:", FC.hex(" ").upper(), "| FD:", FD.hex(" ").upper(), "| hold frame (p_des=0):", frame(0.0).hex(" ").upper())
    print(f"logs -> {a.log_dir}")
    sys.exit(0)

T_SIM = [0.0]


def now():
    return T_SIM[0] if a.simulate else time.time()


class FakeBus:
    """Mock joint with stiction (NOT hardware data)."""

    def __init__(self):
        self.p, self.v, self.tau, self.on, self.cmd = 0.3, 0.0, 0.0, False, None

    def send(self, data):
        if data == FD:
            self.on, self.tau = False, 0.0
        elif data == FC:
            self.on = True
        elif self.on:
            pu = (data[0] << 8) | data[1]
            ku = ((data[3] & 0xF) << 8) | data[4]
            du = (data[5] << 4) | (data[6] >> 4)
            self.cmd = (uint_to_float(pu, -PMAX, PMAX, 16), uint_to_float(ku, 0, 500, 12), uint_to_float(du, 0, 5, 12))

    def recv(self, timeout=0):
        T_SIM[0] += 1.0 / HZ
        for _ in range(4):
            dt = 1.0 / HZ / 4
            self.tau = self.cmd[1] * (self.cmd[0] - self.p) + self.cmd[2] * (0 - self.v) if (self.on and self.cmd) else 0.0
            fr = 0.25
            if abs(self.v) < 1e-3 and abs(self.tau) <= fr:
                self.v = 0.0
                continue
            self.v += (self.tau - math.copysign(fr, self.tau if abs(self.v) < 1e-3 else self.v) - 0.4 * self.v) / 0.02 * dt
            self.p += self.v * dt
        pu = float_to_uint(self.p, -PMAX, PMAX, 16)
        vu = float_to_uint(self.v, -VMAX, VMAX, 12)
        tu = float_to_uint(max(-0.98 * TMAX, min(0.98 * TMAX, self.tau)), -TMAX, TMAX, 12)
        d = bytes([MOTOR_ID, pu >> 8, pu & 0xFF, vu >> 4, ((vu & 0xF) << 4) | (tu >> 8), tu & 0xFF, 0, 0])
        return type("M", (), {"arbitration_id": 0x10 + MOTOR_ID, "data": d})()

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
base = os.path.join(a.log_dir, stamp + "_nudge")
f_fr, f_su = open(base + "_frames.csv", "w", newline=""), open(base + "_summary.csv", "w", newline="")
w_fr, w_su = csv.writer(f_fr), csv.writer(f_su)
w_fr.writerow(["amp_deg", "t_s", "p_des_rel_deg", "p_rel_deg", "v_rad_s", "tau_Nm", "error_code", "p_raw_code"])
w_su.writerow(["amp_deg", "max_pos_deg", "min_neg_deg", "ratio_pos", "ratio_neg", "peak_abs_tau_Nm", "peak_abs_v_rad_s", "stop_reason"])
with open(base + "_meta.json", "w") as f:
    json.dump({"args": vars(a), "motor_id": MOTOR_ID, "ranges": RANGES, "scale_assumed": RANGES["params_07_23_24_25"][0] == 0,
               "started": time.strftime("%Y-%m-%d %H:%M:%S"),
               "category": "MOCK (not hardware)" if a.simulate else "manual bench (not ROS 2), motor energized in MIT mode",
               "note": "deg values are in the ASSUMED position scale; + direction UNKNOWN; zero offset UNKNOWN"}, f, indent=2)
print(f"logging to {base}_*.csv|json")
if RANGES["params_07_23_24_25"][0] == 0:
    print(f"WARNING: 07-23=0 -> position scale ASSUMED +-{PMAX} rad; real motion may be smaller (or larger) than the printed degrees.")

fd = sys.stdin.fileno() if (sys.stdin.isatty() and not a.simulate) else None
old_tty = termios.tcgetattr(fd) if fd is not None else None
abort = None
p_cur = 0.0


def key_q():
    return fd is not None and select.select([sys.stdin], [], [], 0)[0] and sys.stdin.read(1).lower() == "q"


def hold(seconds, p_hold):
    for _ in range(int(seconds * HZ)):
        tx(frame(p_hold))
        read_fb(1.0 / HZ)
        if not a.simulate:
            time.sleep(1.0 / HZ)


def run_amp(A, p0):
    global abort, p_cur
    pts = profile(A)
    t0 = now()
    pos_max = neg_min = 0.0
    peak_tau = peak_v = 0.0
    miss = 0
    for i, rel in enumerate(pts):
        tx(frame(p0 + rel))
        fb = read_fb(1.0 / HZ)
        t = now() - t0
        if fb is None:
            miss += 1
            if miss >= 5:
                abort = "no feedback x5"
                return "no feedback"
        else:
            miss = 0
            p_cur = fb.position
            pr = math.degrees(fb.position - p0)
            pos_max, neg_min = max(pos_max, pr), min(neg_min, pr)
            peak_tau, peak_v = max(peak_tau, abs(fb.torque)), max(peak_v, abs(fb.velocity))
            code = int(round((fb.position + PMAX) / (2 * PMAX) * 65535))
            w_fr.writerow([A, f"{t:.3f}", f"{math.degrees(rel):+.3f}", f"{pr:+.3f}", f"{fb.velocity:+.3f}",
                           f"{fb.torque:+.3f}", fb.error_code, code])
            if fb.error_code != 0:
                abort = f"error_code {fb.error_code}"
            elif abs(fb.velocity) > a.max_v:
                abort = f"speed {fb.velocity:+.2f} rad/s > max-v"
            elif abs(fb.torque) > 1.5 * a.max_torque:
                abort = f"torque {fb.torque:+.2f} Nm > 1.5*max-torque"
            elif abs(pr) > 2.5 * max(amps):
                abort = f"travel {pr:+.1f} deg > 2.5*A_max"
            elif key_q():
                abort = "operator key q"
            if abort:
                break
        if not a.simulate:
            time.sleep(max(0.0, t0 + (i + 1) / HZ - now()))
    f_fr.flush()
    reason = "ABORT: " + abort if abort else "ok"
    w_su.writerow([A, f"{pos_max:.3f}", f"{neg_min:.3f}", f"{pos_max / A:.2f}", f"{-neg_min / A:.2f}", f"{peak_tau:.2f}",
                   f"{peak_v:.2f}", reason])
    f_su.flush()
    print(f"[A=+-{A:g} deg] achieved +{pos_max:.2f} / {neg_min:.2f} deg (ratio {pos_max / A:.2f} / {-neg_min / A:.2f}), "
          f"peak |tau| {peak_tau:.2f} Nm, peak |v| {peak_v:.2f} rad/s -> {reason}")
    return reason


try:
    ok_id, msg_id = id_sanity(lambda: tx(FD), read_fb)
    print(msg_id)
    if not ok_id:
        sys.exit("refuse: " + msg_id)
    tx(FD)
    fb = read_fb(0.5)
    if fb is None:
        sys.exit(f"no feedback from ID {MOTOR_ID}; abort (nothing else sent)")
    p0 = fb.position
    print(f"motor {MOTOR_ID}: start p = {p0:+.4f} rad (assumed scale), error_code={fb.error_code}; amplitudes {amps} deg, "
          f"Kp={a.kp} Kd={a.kd}, est. peak torque {est:.2f} Nm")
    if fb.error_code != 0 or abs(p0) > PMAX - 0.2:
        sys.exit("error_code != 0 or p0 too close to the +-PMAX range; nothing sent")
    if fd is not None:
        if not confirm_go(MOTOR_ID, "Only THIS joint may move. Hand on E-stop, leg supported, area clear."):
            sys.exit("cancelled")
        tty.setcbreak(fd, termios.TCSADRAIN)
    tx(FD)
    fb = read_fb(0.5)  # re-read the start position AFTER the operator confirmed (the joint may have been moved meanwhile)
    if fb is None:
        sys.exit(f"no feedback from ID {MOTOR_ID}; abort (nothing else sent)")
    if abs(fb.position - p0) > 0.01:
        print(f"NOTE: the joint moved {math.degrees(fb.position - p0):+.2f} deg since the first reading; using the new start")
    p0 = fb.position
    if fb.error_code != 0 or abs(p0) > PMAX - 0.2:
        sys.exit("error_code != 0 or the new start is too close to the range limit; nothing sent")
    tx(FC)
    p_cur = p0
    hold(0.5, p0)
    for A in amps:
        if run_amp(A, p0) != "ok":
            break
        hold(0.3, p0)
except KeyboardInterrupt:
    abort = abort or "Ctrl+C"
    print("\nCtrl+C: holding position 1 s, then FD")
finally:
    if abort:
        try:
            hold(1.0, p_cur)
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
    f_su.close()
    bus.shutdown()
print(("MOCK; " if a.simulate else "manual bench; ") + f"files: {base}_frames.csv, _summary.csv, _meta.json")
