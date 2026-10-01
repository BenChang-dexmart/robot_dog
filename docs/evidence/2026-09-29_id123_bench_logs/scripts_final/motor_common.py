"""Shared motor selection for the bench scripts (motor_*.py). No CAN I/O here.

MIT quantization ranges are set by drive parameters (MIT v7 p.11, unit 0.1, 0 = default):
  07-23 -> position range +-(par/10) rad   (0 -> default 12.5)
  07-24 -> velocity range +-(par/10) rad/s (0 -> default 65.0)
  07-25 -> torque   range +-(par/10) Nm    (0 -> default 18.0)
Only ID 6 has a preflight (docs/evidence/2026-09-29_preflight_id6.jsonl: 07-23=32, 07-24=0, 07-25=600).
For any other motor the three parameters MUST be given explicitly (read them with A_HMI or SDO first);
a wrong range silently rescales position and torque.
"""
import sys

DEFAULTS = {"p": 12.5, "v": 65.0, "t": 18.0}
ID6_PARAMS = (32, 0, 600)  # 07-23, 07-24, 07-25 from the ID 6 preflight


def add_motor_args(ap):
    g = ap.add_argument_group("motor selection (required for any motor other than 6)")
    g.add_argument("--motor-id", type=int, default=6, help="MIT motor id 1..15 (CAN cmd id = id, feedback = 0x10+id)")
    g.add_argument("--par-07-23", type=int, default=None, help="drive parameter 07-23 (position range, 0.1 rad units; 0=default 12.5 rad)")
    g.add_argument("--par-07-24", type=int, default=None, help="drive parameter 07-24 (velocity range, 0.1 rad/s units; 0=default 65)")
    g.add_argument("--par-07-25", type=int, default=None, help="drive parameter 07-25 (torque range, 0.1 Nm units; 0=default 18)")


def _range(par, default):
    return default if par == 0 else par / 10.0


def resolve_motor(a):
    """Return (MOTOR_ID, LIMITS, RANGES). Exits with an explanation if the choice is unsafe/unknown."""
    from can_control.mit_codec import MITLimits

    mid = a.motor_id
    if not 1 <= mid <= 15:
        sys.exit("refuse: --motor-id must be 1..15 (feedback for IDs above 0x0F cannot be decoded reliably: "
                 "the error nibble overlaps the ID)")
    params = (a.par_07_23, a.par_07_24, a.par_07_25)
    if all(p is None for p in params):
        if mid != 6:
            sys.exit(f"refuse: motor {mid} has no verified MIT range. Read its drive parameters 07-23, 07-24, 07-25 "
                     "(A_HMI or SDO) and pass --par-07-23 --par-07-24 --par-07-25 (0 = protocol default). "
                     "The ID 6 values (32/0/600) must NOT be reused for other motors.")
        params = ID6_PARAMS
    elif any(p is None for p in params):
        sys.exit("refuse: give all three of --par-07-23 --par-07-24 --par-07-25")
    if any(p < 0 for p in params):
        sys.exit("refuse: parameters must be >= 0")
    pmax = _range(params[0], DEFAULTS["p"])
    vmax = _range(params[1], DEFAULTS["v"])
    tmax = _range(params[2], DEFAULTS["t"])
    ranges = {"p": pmax, "v": vmax, "tff": tmax, "params_07_23_24_25": list(params),
              "source": "ID 6 preflight (docs/evidence/2026-09-29_preflight_id6.jsonl)" if all(x is None for x in (a.par_07_23, a.par_07_24, a.par_07_25)) and mid == 6 else "operator supplied"}
    limits = MITLimits(p=(-pmax, pmax), v=(-vmax, vmax), tff=(-tmax, tmax))
    if mid != 6:
        print(f"NOTE: motor {mid}: direction, zero and mechanical limits are UNKNOWN; range p=+-{pmax} rad, "
              f"v=+-{vmax} rad/s, tff=+-{tmax} Nm from operator-supplied parameters. Measure the hand range first.")
    return mid, limits, ranges


# ---- shared-bus safety helpers -------------------------------------------------------------
import atexit  # noqa: E402
import time  # noqa: E402

_FOREIGN = {}


def note_foreign(m, motor_id):
    """Count frames from other CAN IDs seen while talking to `motor_id` (shared bus)."""
    aid = getattr(m, "arbitration_id", None)
    if m is not None and aid is not None and aid != 0x10 + motor_id:
        _FOREIGN[aid] = _FOREIGN.get(aid, 0) + 1


@atexit.register
def _report_foreign():
    if _FOREIGN:
        seen = ", ".join(f"0x{k:03X}: {v}" for k, v in sorted(_FOREIGN.items()))
        print(f"NOTE: other CAN IDs were seen on the shared bus during this run ({seen}). "
              "Another sender or motor was active - check that motor IDs are unique.")


def confirm_go(motor_id, prefix=""):
    """The operator must type the target ID back, so a wrong --motor-id on a shared bus is caught."""
    ans = input(f"{prefix} Target = MOTOR {motor_id} (command id 0x{motor_id:03X}, feedback id 0x{0x10 + motor_id:03X}). "
                f"Type 'go {motor_id}' to start: ").strip()
    return ans == f"go {motor_id}"


def id_sanity(send_fd, read_fb, n=15, min_ok=0.8, max_spread=0.2):
    """Idle check before energizing: n FD pings at 10 Hz; expect clean, steady feedback from THIS id only."""
    ok, ps = 0, []
    for _ in range(n):
        send_fd()
        try:
            fb = read_fb(0.1)
        except Exception:  # noqa: BLE001  (e.g. codec rejects a frame with a mismatching id nibble)
            fb = None
        if fb is not None:
            ok += 1
            ps.append(fb.position)
        time.sleep(0.1)
    if ok < min_ok * n:
        return False, (f"only {ok}/{n} valid feedback frames from this ID - wrong ID, no power, or two motors "
                       "sharing the same ID on the bus")
    spread = max(ps) - min(ps)
    if spread > max_spread:
        return False, (f"position moved {spread:.2f} rad during the 1.5 s idle check - is someone moving the joint, "
                       "or do two motors share this ID?")
    return True, f"ID check OK: {ok}/{n} valid feedback frames, position spread {spread:.4f} rad"
