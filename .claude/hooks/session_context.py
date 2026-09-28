#!/usr/bin/env python3
"""SessionStart hook: tell Claude whether real CAN hardware is currently attached."""

from pathlib import Path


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


def main() -> None:
    interfaces = can_status()
    if interfaces:
        text = (f"HARDWARE LIVE: CAN interface(s) present: {', '.join(interfaces)}. "
                "Real motors may be on the bus. can_guard denies raw TX, interface config and MOTION; "
                "Gate A/B actions require per-call operator approval. Follow CLAUDE.md safety rules.")
    else:
        text = "HARDWARE: no CAN interface present on this machine; only mock backend runs are possible."
    print(text)


if __name__ == "__main__":
    main()
