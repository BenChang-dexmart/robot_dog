#!/usr/bin/env python3
"""SessionStart hook: tell Claude whether real CAN hardware is attached, who owns the bus, and whether the TX fence
stamp is current. ~/claude-harness-v2/session.py runs it too, for sessions started outside this directory."""

import importlib.util
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
POLICY = ("Operator policy of 2026-09-30: Claude may read, listen, send FD / SDO-read frames, configure CAN "
          "interfaces and run the driver with RX_ONLY / FD_ONLY without asking; signals that can make a motor run "
          "(MOTION, FC, MIT command frames, set zero, SDO writes) are operator-only. FD releases torque: make sure "
          "no motor holds a load first.")


def can_status(sys_net: str = "/sys/class/net") -> list[str]:
    found = []
    for iface in sorted(Path(sys_net).glob("*")):
        try:
            if (iface / "type").read_text().strip() == "280":
                state = (iface / "operstate").read_text().strip()
                found.append(f"{iface.name} ({state})")
        except OSError:
            continue
    return found


def load_guard():
    spec = importlib.util.spec_from_file_location("dexmart_can_guard_status", HERE / "can_guard.py")
    if spec is None or spec.loader is None:
        raise ImportError("can_guard.py not found")
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def main() -> None:
    interfaces = can_status()
    if not interfaces:
        print("HARDWARE: no CAN interface present on this machine; only mock backend runs are possible.")
        return
    lines = [f"HARDWARE LIVE: CAN interface(s) present: {', '.join(interfaces)}. Real motors may be on the bus.",
             POLICY]
    try:
        guard = load_guard()
        locked = sorted(guard.locked_channels())
        ok, detail = guard.fence_status()
        lines.append(f"Bus owners: {', '.join(locked)} held by a running DEXMART driver." if locked
                     else "Bus owners: no DEXMART driver holds a CAN interface.")
        lines.append(f"TX fence stamp: {'valid' if ok else 'NOT valid'} ({detail})."
                     + ("" if ok else f" A socketcan motor launch is denied until `{guard.FENCE_TEST_COMMAND}` passes."))
    except Exception as exc:
        lines.append(f"Guard status unavailable ({type(exc).__name__}: {exc}).")
    print(" ".join(lines))


if __name__ == "__main__":
    main()
