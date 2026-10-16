"""Unify drive EEPROM registers across the dog's PJI106 motors (operator-run; authorized 2026-10-16).

Dry run (default) only reads and prints current EEP -> target. --write writes the planned values to EEP with
write_many (read-back checked); EEP applies after a power cycle. Frames are guarded: uploads always; with --write
also 2-byte expedited downloads (0x2B) to the EEP address of a planned register; everything else is refused
(no NMT, no RAM write, no MIT/FC/FD).

Never touched: 09-19 node id; 01-23/01-24 per-motor external encoder position calibration (unifying moves the
zero); 07-23/07-24/07-25 MIT ranges, differ by joint type and match config/motors.json; 01-11 control mode;
09-25/06-27 reserved in the DRIVERLIST.

usage (from ~/桌面/Dexmart/mit_hmi):
  python3 ../robot_dog/scratch/param_unify.py <tty> <node,node,...> [--write]
  python3 ../robot_dog/scratch/param_unify.py x 1 --selftest
"""
import sys

sys.path.insert(0, "src")
from dexmart.motor import ParamId  # noqa: E402

COMMON = {"01-10": 0, "01-31": 910, "03-05": 100, "04-01": 2000, "04-09": 2000, "05-30": 1, "06-29": 2017,
          "09-27": 4368}
HIP_THIGH, CALF = {1, 2, 4, 7, 8, 10}, {3, 9, 11, 12}
NEVER_WRITE = {"09-19", "01-23", "01-24", "07-23", "07-24", "07-25", "01-11", "09-25", "06-27"}
NOT_TOUCHED_SHOWN = ("01-23", "01-24", "09-25", "06-27")
assert not (set(COMMON) | {"03-01"}) & NEVER_WRITE
EEP_ADDR = {ParamId.parse(p).address("eep") for p in (*COMMON, "03-01")}


def plan_for(node: int) -> dict[str, int]:
    return {**COMMON, "03-01": 1000 if node in HIP_THIGH else 60}


def allowed(can_id: int, data: bytes, write: bool) -> bool:
    if not (0x601 <= can_id <= 0x67F and len(data) == 8):
        return False
    if data[0] in (0x40, 0x60, 0x70, 0x80):
        return True
    return write and data[0] == 0x2B and (data[1] | data[2] << 8, data[3]) in EEP_ADDR


def selftest() -> None:
    def frame(i, s, cmd=0x2B):
        return bytes([cmd, i & 0xFF, i >> 8, s, 0x64, 0, 0, 0])
    eep, ram, cal = (ParamId.parse(p).address(t) for p, t in (("03-05", "eep"), ("03-05", "ram"), ("01-23", "eep")))
    assert allowed(0x603, bytes([0x40, 0x00, 0x10, 0, 0, 0, 0, 0]), False)
    assert allowed(0x603, frame(*eep), True)
    assert not allowed(0x603, frame(*eep), False)
    assert not allowed(0x603, frame(*ram), True)
    assert not allowed(0x603, frame(*cal), True)
    assert not allowed(0x000, bytes([0x80, 0, 0, 0, 0, 0, 0, 0]), True)
    assert not allowed(0x003, bytes([0xFF] * 7 + [0xFD]), True)
    assert not allowed(0x603, frame(*eep, cmd=0x23), True)
    print("selftest ok")


def main() -> int:
    if "--selftest" in sys.argv:
        selftest()
        return 0
    tty, nodes, write = sys.argv[1], [int(n) for n in sys.argv[2].split(",")], "--write" in sys.argv
    bad = [n for n in nodes if n not in HIP_THIGH | CALF]
    if bad:
        print(f"refused: nodes {bad} are not in the joint-group table")
        return 2

    from dexmart.controller import Controller
    from dexmart.transport.soulde_serial import SouldeSerialTransport

    def guard(orig):
        def send(self, frame, *rest):
            if not allowed(frame.can_id, bytes(frame.data), write):
                raise OSError(f"param_unify refused 0x{frame.can_id:X} {bytes(frame.data).hex()}")
            return orig(self, frame, *rest)
        return send

    SouldeSerialTransport.send = guard(SouldeSerialTransport.send)
    SouldeSerialTransport.send_on_channel = guard(SouldeSerialTransport.send_on_channel)

    status = 0
    with Controller.soulde_serial(tty, 0, auto_preop=False) as ctl:
        for node in nodes:
            plan = plan_for(node)
            try:
                m = ctl.add_motor(node, "PJI106", watchdog=None)
                print(f"node {node} ({m.identity.firmware_version})", flush=True)
                for pid in [p for p in plan if m.param_info(p).check_drive_range]:
                    lo, hi = m.read_raw(pid, "min"), m.read_raw(pid, "max")
                    if not lo <= plan[pid] <= hi:  # e.g. 01-31/05-30 are 0..0 on firmware 2026052510Test
                        print(f"  {pid}: drive range {lo}..{hi} on this firmware, skipped (not written)")
                        del plan[pid]
                for pid, target in sorted(plan.items()):
                    cur = m.read_raw(pid, "eep")
                    print(f"  {pid} {m.param_info(pid).name}: {cur} -> {target}  {'same' if cur == target else 'CHANGE'}")
                for pid in NOT_TOUCHED_SHOWN:
                    print(f"  {pid}: {m.read_raw(pid, 'eep')}  not touched")
                if write:
                    results = m.write_many(plan, "eep", confirm=True, skip_unchanged=True)
                    for r in results:
                        print(f"  {r}")
                    if any(r.status in ("failed", "not_run") for r in results):
                        print(f"STOP: write failed on node {node}")
                        return 1
            except Exception as exc:
                print(f"node {node}: {type(exc).__name__}: {exc}", flush=True)
                if write:
                    print(f"STOP at node {node}")
                    return 1
                status = 1
    if write:
        print("power-cycle the motors (no load), then re-run param_dump_readonly.py and param_compare.py")
    return status


if __name__ == "__main__":
    sys.exit(main())
