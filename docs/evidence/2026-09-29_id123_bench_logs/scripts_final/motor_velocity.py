#!/usr/bin/env python3
"""Motor (--motor-id, default 6): bounded velocity-mode move (Kp=0, Kd=1, v_des ramp). Operator-run. Default = DRY RUN.

Torque law (MIT v7 p.9): tau = Kp*(p_des-p) + Kd*(v_des-v) + tau_ff. With Kp=0, tau ~= Kd*(v_des-v).
Guards (all stop the move -> v_des=0 for 0.5 s -> FD):
  * travel |p-p0| >= --max-deg
  * feedback torque |t| > --max-torque
  * feedback error_code != 0, or no feedback for 5 frames in a row
  * total time > --max-s;  Ctrl+C / any exception
Ranges: ID 6 preflight values (p +-3.2 rad, tff +-60 Nm). Direction/limits of the joint are UNKNOWN.
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "/home/ben.chang@dexmart.local/桌面/Dexmart/中研院機器狗")
from motor_common import add_motor_args, confirm_go, id_sanity, note_foreign, resolve_motor  # noqa: E402
from can_control.mit_codec import (MITCommand, SpecialCommand,
                                   decode_feedback, pack_control,
                                   pack_special_command)

HZ = 50.0

ap = argparse.ArgumentParser()
add_motor_args(ap)
ap.add_argument("--rpm", type=float, default=60.0, help="target speed, sign = direction")
ap.add_argument("--kd", type=float, default=1.0)
ap.add_argument("--ramp-s", type=float, default=1.0, help="time to ramp v_des from 0 to target")
ap.add_argument("--max-deg", type=float, default=15.0, help="stop when travel reaches this")
ap.add_argument("--max-torque", type=float, default=3.0, help="stop when |feedback torque| exceeds (Nm)")
ap.add_argument("--max-s", type=float, default=3.0)
ap.add_argument("--iface", default="can0")
ap.add_argument("--send", action="store_true", help="really transmit on CAN")
a = ap.parse_args()
MOTOR_ID, LIMITS, RANGES = resolve_motor(a)
PMAX, VMAX, TMAX = RANGES["p"], RANGES["v"], RANGES["tff"]
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)

if abs(a.rpm) > 60 or a.kd > 2 or a.max_deg > 30 or a.max_torque > 6.5 or a.max_s > 5:
    sys.exit("refuse: |rpm|<=60, kd<=2, max-deg<=30, max-torque<=6.5, max-s<=5 in this script")
v_target = a.rpm * 2 * math.pi / 60.0


def frame(v):
    return pack_control(MITCommand(p=0.0, v=v, kp=0.0, kd=a.kd, tff=0.0), MOTOR_ID, LIMITS)


def v_at(t):
    return v_target * min(1.0, t / a.ramp_s)


if not a.send:
    print(f"DRY RUN (no CAN). target {a.rpm} RPM = {v_target:.3f} rad/s, kd={a.kd}, ramp {a.ramp_s}s")
    print(f"guards: travel<={a.max_deg} deg, |torque|<={a.max_torque} Nm, time<={a.max_s}s")
    print("FC   :", pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE).hex(" ").upper())
    for t in (0.0, a.ramp_s / 2, a.ramp_s):
        print(f"v(t={t:.2f}s)={v_at(t):+.3f} rad/s, max tau if stuck = {a.kd * v_at(t):.2f} Nm ->", frame(v_at(t)).hex(" ").upper())
    print("stop :", frame(0.0).hex(" ").upper())
    print("FD   :", pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE).hex(" ").upper())
    sys.exit(0)

import can  # noqa: E402

bus = can.Bus(interface="socketcan", channel=a.iface)
FD = pack_special_command(MOTOR_ID, SpecialCommand.EXIT_MOTOR_MODE)
FC = pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE)


def tx(data):
    assert len(data) == 8
    bus.send(can.Message(arbitration_id=MOTOR_ID, data=data, is_extended_id=False))


def read_fb(timeout):
    end = time.time() + timeout
    while time.time() < end:
        m = bus.recv(0.02)
        note_foreign(m, MOTOR_ID)
        if m and m.arbitration_id == 0x10 + MOTOR_ID and len(m.data) == 8:
            return decode_feedback(m.arbitration_id, m.data, LIMITS)
    return None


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
    print(f"current p0 = {p0:.4f} rad, error_code={fb.error_code}")
    print(f"will ramp to {a.rpm} RPM ({v_target:+.2f} rad/s) over {a.ramp_s}s; stop at {a.max_deg} deg travel "
          f"or |t|>{a.max_torque} Nm or {a.max_s}s")
    if not confirm_go(MOTOR_ID, "Hand on E-stop, leg supported, area clear."):
        sys.exit("cancelled")
    tx(FD)
    fb = read_fb(0.5)  # re-read the start position AFTER the operator confirmed (the joint may have been moved meanwhile)
    if fb is None:
        sys.exit(f"no feedback from ID {MOTOR_ID}; abort (nothing else sent)")
    if abs(fb.position - p0) > 0.01:
        print(f"NOTE: the joint moved {math.degrees(fb.position - p0):+.2f} deg since the first reading; using the new start")
    p0 = fb.position
    tx(FC)
    t0 = time.time()
    miss = 0
    reason = "time limit"
    i = 0
    while True:
        t = time.time() - t0
        if t > a.max_s:
            break
        tx(frame(v_at(t)))
        fb = read_fb(1.0 / HZ)
        if fb is None:
            miss += 1
            if miss >= 5:
                reason = "no feedback x5"
                break
        else:
            miss = 0
            travel = math.degrees(fb.position - p0)
            print(f"{i:3d} t={t:4.2f} v_des={v_at(t):+.2f} fb_p={fb.position:.4f} travel={travel:+6.2f}deg "
                  f"v={fb.velocity:+.2f} tau={fb.torque:+.2f} err={fb.error_code}")
            if fb.error_code != 0:
                reason = f"error_code {fb.error_code}"
                break
            if abs(travel) >= a.max_deg:
                reason = "travel limit"
                break
            if abs(fb.torque) > a.max_torque:
                reason = "torque limit"
                break
        time.sleep(max(0.0, t0 + (i + 1) / HZ - time.time()))
        i += 1
    print("STOP reason:", reason)
    for _ in range(int(0.5 * HZ)):
        tx(frame(0.0))
        fb = read_fb(1.0 / HZ)
        time.sleep(1.0 / HZ)
        if fb is not None:
            print(f"stop fb_p={fb.position:.4f} travel={math.degrees(fb.position - p0):+6.2f}deg v={fb.velocity:+.2f}")
finally:
    try:
        tx(FD)
        print("FD sent (motor mode exit)")
    except Exception as exc:  # noqa: BLE001
        print("FD failed:", exc)
    bus.shutdown()
