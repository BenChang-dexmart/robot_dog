#!/usr/bin/env python3
"""ID 6: relative +/-5 deg MIT move (operator-run). Default is DRY RUN: no CAN opened.

Sequence with --send: FD-ping (read current p0) -> confirm -> FC -> hold p0 0.5 s
-> ramp to p0+delta -> hold -> ramp back -> FD. Ctrl+C / any error -> FD.
Ranges are the ID 6 preflight values (p +-3.2 rad, tff +-60 Nm), evidence
docs/evidence/2026-09-29_preflight_id6.jsonl. Kp/Kd are untested proposals.
"""
import argparse
import math
import sys
import time

sys.path.insert(0, "/home/ben.chang@dexmart.local/桌面/Dexmart/中研院機器狗")
from can_control.mit_codec import (MITCommand, MITLimits, SpecialCommand,
                                   decode_feedback, pack_control,
                                   pack_special_command)

MOTOR_ID = 6
LIMITS = MITLimits(p=(-3.2, 3.2), tff=(-60.0, 60.0))
HZ = 50.0

ap = argparse.ArgumentParser()
ap.add_argument("--deg", type=float, default=5.0)
ap.add_argument("--kp", type=float, default=5.0)
ap.add_argument("--kd", type=float, default=0.5)
ap.add_argument("--ramp-s", type=float, default=1.0)
ap.add_argument("--hold-s", type=float, default=1.0)
ap.add_argument("--no-return", action="store_true")
ap.add_argument("--iface", default="can0")
ap.add_argument("--p0", type=float, help="dry-run only: assumed current position (rad)")
ap.add_argument("--send", action="store_true", help="really transmit on CAN")
a = ap.parse_args()

if abs(a.deg) > 10 or a.kp > 20 or a.kd > 2:
    sys.exit("refuse: deg<=10, kp<=20, kd<=2 in this script")
delta = math.radians(a.deg)


def frame(p):
    return pack_control(MITCommand(p=p, v=0.0, kp=a.kp, kd=a.kd, tff=0.0), MOTOR_ID, LIMITS)


def trajectory(p0):
    n_ramp = max(1, int(a.ramp_s * HZ))
    n_hold = int(a.hold_s * HZ)
    pts = [p0] * int(0.5 * HZ)
    pts += [p0 + delta * (i / n_ramp) for i in range(1, n_ramp + 1)]
    pts += [p0 + delta] * n_hold
    if not a.no_return:
        pts += [p0 + delta * (1 - i / n_ramp) for i in range(1, n_ramp + 1)]
        pts += [p0] * int(0.5 * HZ)
    return pts


if not a.send:
    p0 = a.p0 if a.p0 is not None else 0.0
    pts = trajectory(p0)
    print(f"DRY RUN (no CAN). p0={p0} rad, target={p0 + delta:.5f} rad ({a.deg} deg = {delta:.5f} rad)")
    print(f"kp={a.kp} kd={a.kd}, {len(pts)} frames @ {HZ:.0f} Hz = {len(pts) / HZ:.1f} s")
    print("FC  :", pack_special_command(MOTOR_ID, SpecialCommand.ENTER_MOTOR_MODE).hex(" ").upper())
    print("hold:", frame(p0).hex(" ").upper())
    print("goal:", frame(p0 + delta).hex(" ").upper())
    sys.exit(0)

import can  # noqa: E402

bus = can.Bus(interface="socketcan", channel=a.iface)
FD = bytes.fromhex("FFFFFFFFFFFFFFFD")
FC = bytes.fromhex("FFFFFFFFFFFFFFFC")


def tx(data):
    assert len(data) == 8
    bus.send(can.Message(arbitration_id=MOTOR_ID, data=data, is_extended_id=False))


def read_fb(timeout):
    end = time.time() + timeout
    while time.time() < end:
        m = bus.recv(0.05)
        if m and m.arbitration_id == 0x10 + MOTOR_ID and len(m.data) == 8:
            return decode_feedback(m.arbitration_id, m.data, LIMITS)
    return None


try:
    tx(FD)
    fb = read_fb(0.5)
    if fb is None:
        sys.exit("no feedback from ID 6; abort (nothing else sent)")
    p0 = fb.position
    print(f"current p0 = {p0:.4f} rad ({math.degrees(p0):.2f} deg raw), error_code={fb.error_code}")
    if not (-3.2 < p0 + delta < 3.2 and -3.2 < p0 < 3.2):
        sys.exit("target outside +-3.2 rad; abort")
    pts = trajectory(p0)
    print(f"will move {a.deg} deg (+{delta:.4f} rad) to {p0 + delta:.4f} rad, kp={a.kp} kd={a.kd}, {len(pts) / HZ:.1f} s")
    if input("Hand on E-stop, area clear. Type 'go' to start: ").strip() != "go":
        sys.exit("cancelled")
    tx(FC)
    t0 = time.time()
    for i, p in enumerate(pts):
        tx(frame(p))
        fb = read_fb(1.0 / HZ)
        if fb is not None:
            print(f"{i:3d} cmd={p:.4f} fb={fb.position:.4f} v={fb.velocity:+.2f} t={fb.torque:+.2f}")
        time.sleep(max(0.0, t0 + (i + 1) / HZ - time.time()))
finally:
    try:
        tx(FD)
        print("FD sent (motor mode exit)")
    except Exception as exc:  # noqa: BLE001
        print("FD failed:", exc)
    bus.shutdown()
