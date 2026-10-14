"""Offline: deploy/ipc/can_setup.sh role assignment by bus traffic.

A fake sysfs tree (DEXMART_SYSFS_NET), and fake `ip`, `candump`, `timeout` on PATH. The fake `ip` logs every call and
applies `link set OLD name NEW` by renaming the fake sysfs directory. The fake `candump` prints a frame only for an
interface whose fake sysfs directory holds a `hears_imu` marker. On-board interfaces use three opt-in markers: `bitrate`
(what `ip -details link show` reports), `listen_only` (the `<LISTEN-ONLY>` flag in that output) and `set_fails` (every
`ip link set` on it fails). Nothing touches a real CAN interface.
"""

from __future__ import annotations

import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "deploy" / "ipc" / "can_setup.sh"

FAKE_IP = """#!/bin/bash
echo "ip $*" >> "$FAKE_CAN_LOG"
# opt-in on-board fake (`bitrate` marker): the dbitrate line comes first on purpose, a substring match would read it
if [ "$1" = -details ] && [ "$2" = link ] && [ "$3" = show ]; then
  [ -f "$DEXMART_SYSFS_NET/$4/listen_only" ] && printf '      can <LISTEN-ONLY> state ERROR-ACTIVE restart-ms 100\\n'   # opt-in (`listen_only` marker): the flag line comes first, as in real ip
  [ -f "$DEXMART_SYSFS_NET/$4/bitrate" ] && printf '      dbitrate 2000000 dsample-point 0.750\\n      bitrate %s sample-point 0.875\\n' "$(cat "$DEXMART_SYSFS_NET/$4/bitrate")"
  exit 0
fi
[ "$1" = link ] && [ "$2" = set ] || exit 0
[ -d "$DEXMART_SYSFS_NET/$3" ] || exit 1
[ -e "$DEXMART_SYSFS_NET/$3/set_fails" ] && exit 1   # opt-in (`set_fails` marker): every `ip link set` on this interface fails
if [ "$4" = name ]; then
  [ -e "$DEXMART_SYSFS_NET/$5" ] && exit 1   # real ip: RTNETLINK "File exists"
  mv "$DEXMART_SYSFS_NET/$3" "$DEXMART_SYSFS_NET/$5" || exit 1
fi
exit 0
"""

FAKE_CANDUMP = """#!/bin/bash
echo "candump $*" >> "$FAKE_CAN_LOG"
[ -e "$DEXMART_SYSFS_NET/$3/hears_imu" ] && echo "  $3  0C8   [8]  00 01 02 03 04 05 06 07"
exit 0
"""

# emulates timeout(1): a silent bus (candump exits 0 with no output) is reported as 124, as a real timed-out candump is
FAKE_TIMEOUT = """#!/bin/bash
shift
if [ -n "$FAKE_CANDUMP_MISSING" ]; then exit 127; fi
out=$("$@"); st=$?
if [ -n "$out" ]; then echo "$out"; exit "$st"; fi
[ "$st" -eq 0 ] && exit 124
exit "$st"
"""


def make_sysfs(root: Path, adapters: dict[str, str], hears: set[str], up: set[str] = frozenset()) -> Path:
    """adapters: interface name -> driver name ('gs_usb' or 'mttcan'). hears: names whose adapter hears the IMU.
    up: names whose flags say IFF_UP (0x41); every other adapter reads as down."""
    sysfs = root / "sysfs"
    drivers = root / "drivers"
    for drv in ("gs_usb", "mttcan"):
        (drivers / drv).mkdir(parents=True, exist_ok=True)
    sysfs.mkdir(parents=True, exist_ok=True)
    # a non-CAN interface, must never be a candidate
    (sysfs / "eth0").mkdir()
    (sysfs / "eth0" / "type").write_text("1\n")
    for name, drv in adapters.items():
        d = sysfs / name
        d.mkdir()
        (d / "type").write_text("280\n")
        (d / "serial").write_text(f"SER-{name}\n")
        (d / "device").mkdir()
        (d / "device" / "driver").symlink_to(drivers / drv)
        if name in hears:
            (d / "hears_imu").write_text("")
        (d / "flags").write_text("0x41\n" if name in up else "0x1002\n")
    return sysfs


def run(
    tmp_path: Path,
    sysfs: Path,
    motor: str = "can_motor",
    imu: str = "can_imu",
    candump_missing: bool = False,
    motor_vcans: str = "",
) -> tuple[subprocess.CompletedProcess, list[str]]:
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir(exist_ok=True)
    for name, body in (("ip", FAKE_IP), ("candump", FAKE_CANDUMP), ("timeout", FAKE_TIMEOUT)):
        f = fake_bin / name
        f.write_text(body)
        f.chmod(0o755)
    log = tmp_path / "can.log"
    env = {
        "PATH": f"{fake_bin}:/usr/bin:/bin",
        "HOME": str(tmp_path),
        "DEXMART_SYSFS_NET": str(sysfs),
        "DEXMART_CAN_WAIT_S": "0",
        "FAKE_CAN_LOG": str(log),
        "MOTOR_CAN_INTERFACE": motor,
        "IMU_CAN_INTERFACE": imu,
    }
    if candump_missing:
        env["FAKE_CANDUMP_MISSING"] = "1"
    if motor_vcans:
        env["MOTOR_CAN_INTERFACES"] = motor_vcans
    res = subprocess.run(["/bin/bash", str(SCRIPT)], env=env, capture_output=True, text=True, timeout=60)
    calls = log.read_text().splitlines() if log.exists() else []
    return res, calls


def bitrate_sets(calls: list[str]) -> list[tuple[str, str, str, str]]:
    """(iface, bitrate, listen-only value, ...) for every `ip link set X type can bitrate R listen-only V`."""
    out = []
    for c in calls:
        p = c.split()
        if len(p) >= 9 and p[:2] == ["ip", "link"] and p[2] == "set" and p[4] == "type":
            out.append((p[3], p[7], p[9], c))
    return out


def test_swapped_adapters_are_named_by_bus(tmp_path: Path) -> None:
    # the adapter named can_motor hears the IMU; the other one is named can_imu (swapped)
    sysfs = make_sysfs(tmp_path, {"can_motor": "gs_usb", "can_imu": "gs_usb"}, hears={"can_motor"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert not (sysfs / "can_motor" / "hears_imu").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls
    assert "dexmart-can: can_imu up at 500000 (adapter serial SER-can_motor)" in res.stdout


def test_can1_can2_roles(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears={"can2"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert (sysfs / "can_motor" / "device").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls


def test_single_silent_adapter_becomes_motor(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, imu="")
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_motor").is_dir()
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls


def test_none_hears_both_wanted_fails_with_nothing_up(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "IMU not heard on any adapter" in res.stdout
    assert "cannot tell which adapter is on the motor bus" in res.stdout
    assert not any("listen-only off" in c for c in calls)
    assert not any(" name " in c for c in calls)
    # the last ip call is a down: nothing left up
    assert calls[-1].startswith("ip link set ") and calls[-1].endswith(" down")


def test_both_hear_fails(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears={"can1", "can2"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "more than one adapter hears the IMU bus" in res.stdout
    assert not any("listen-only off" in c for c in calls)
    assert calls[-1].endswith(" down")


def test_onboard_can0_is_never_touched(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan", "can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, imu="")
    assert res.returncode == 0, res.stdout + res.stderr
    assert not any("can0" in c.split() for c in calls)
    assert (sysfs / "can0").is_dir()
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls


def test_probe_uses_only_imu_bitrate_listen_only(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears={"can2"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    sets = bitrate_sets(calls)
    decision_index = next(i for i, c in enumerate(calls) if " name " in c)
    probes = [s for s in sets if calls.index(s[3]) < decision_index]
    assert probes, "no probe calls logged"
    assert all(s[1] == "500000" and s[2] == "on" for s in probes)
    assert {s[1] for s in sets} <= {"500000", "1000000"}


def test_blank_roles_do_nothing(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb"}, hears={"can1"})
    res, calls = run(tmp_path, sysfs, motor="", imu="")
    assert res.returncode == 0, res.stdout + res.stderr
    assert calls == []
    assert (sysfs / "can1").is_dir()


def test_one_silent_adapter_both_wanted_becomes_motor(tmp_path: Path) -> None:
    # IMU wanted but not heard and the only adapter in the system: it is taken as the motor bus (2026-10-12 rule)
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_motor").is_dir()
    assert not (sysfs / "can_imu").exists()
    assert ("dexmart-can: IMU not heard on any adapter (check IMU power and cable); "
            "the only adapter is taken as the motor bus") in res.stdout
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls
    assert not any("can_imu" in c for c in calls)


def test_no_adapter_fails_without_touching_any_link(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {}, hears=set())
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "no gs_usb CAN adapter found" in res.stdout
    assert not any(" name " in c for c in calls)
    assert not any("listen-only off" in c for c in calls)


def test_target_name_owned_by_non_candidate_is_never_set(tmp_path: Path) -> None:
    # can0 is the on-board mttcan (not a candidate) and already holds the target name
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan", "can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="can0", imu="")
    assert res.returncode == 1, res.stdout + res.stderr
    for c in calls:
        p = c.split()
        if p[:3] == ["ip", "link", "set"]:
            assert p[3] != "can0", c
    assert "ip link set dxcan0 name can0" in calls
    assert (sysfs / "can0").is_dir()


def test_leftover_dxcan_names_are_resolved(tmp_path: Path) -> None:
    # names left by an aborted earlier run; dxcan1 is the IMU bus
    sysfs = make_sysfs(tmp_path, {"dxcan0": "gs_usb", "dxcan1": "gs_usb"}, hears={"dxcan1"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert (sysfs / "can_motor" / "device").exists()
    assert not (sysfs / "dxcan0").exists() and not (sysfs / "dxcan1").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls


def test_candump_missing_reports_can_utils(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, candump_missing=True)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "can-utils" in res.stdout
    assert not any(" name " in c for c in calls)
    assert not any("listen-only off" in c for c in calls)


def _touches(calls: list[str], name: str) -> bool:
    return any(name in c.split() for c in calls)


def test_both_named_and_up_are_left_alone(tmp_path: Path) -> None:
    # a restart of dexmart-can while the bus runs: nothing is downed, probed or renamed
    sysfs = make_sysfs(tmp_path, {"can_motor": "gs_usb", "can_imu": "gs_usb"}, hears=set(),
                       up={"can_motor", "can_imu"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert not _touches(calls, "can_motor") and not _touches(calls, "can_imu")
    assert calls == []
    assert "dexmart-can: can_motor already up, left untouched" in res.stdout
    assert "dexmart-can: can_imu already up, left untouched" in res.stdout


def test_named_and_up_motor_keeps_the_imu_adapter_resolved(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can_motor": "gs_usb", "can2": "gs_usb"}, hears={"can2"}, up={"can_motor"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 0, res.stdout + res.stderr
    assert not _touches(calls, "can_motor")
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls


def test_named_and_up_motor_with_silent_second_adapter_fails_and_downs_only_that_one(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can_motor": "gs_usb", "can2": "gs_usb"}, hears=set(), up={"can_motor"})
    res, calls = run(tmp_path, sysfs)
    assert res.returncode == 1, res.stdout + res.stderr
    assert not _touches(calls, "can_motor")
    assert "ip link set can2 down" in calls
    assert calls[-1] == "ip link set can2 down"
    assert (sysfs / "can_motor").is_dir()


VCANS = "RR=vcan01,RL=vcan02,FR=vcan11,FL=vcan12"


def test_lone_silent_adapter_is_not_named_when_motor_blank(tmp_path: Path) -> None:
    # a silent 1 Mbit/s motor bus looks silent at 500k: never name or bring up a lone silent adapter as the IMU bus
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="")
    assert res.returncode == 1, res.stdout + res.stderr
    assert (sysfs / "can1").is_dir()
    assert not (sysfs / "can_imu").exists()
    assert not any(" name " in c for c in calls)
    assert not any("listen-only off" in c for c in calls)


def test_lone_silent_adapter_with_motors_on_vcans_is_not_named(tmp_path: Path) -> None:
    # motors on the vcans: MOTOR_CAN_INTERFACE is cleared, the lone silent adapter is not the motor bus and not the IMU bus
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="can_motor", motor_vcans=VCANS)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "IMU not heard on any adapter" in res.stdout
    assert "the only adapter is taken as the motor bus" not in res.stdout
    assert (sysfs / "can1").is_dir()
    assert not (sysfs / "can_motor").exists() and not (sysfs / "can_imu").exists()
    assert not any(" name " in c for c in calls)
    assert not any("listen-only off" in c for c in calls)


def test_heard_adapter_is_imu_with_motors_on_vcans_without_motor_adapter(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can2": "gs_usb"}, hears={"can2"})
    res, calls = run(tmp_path, sysfs, motor="", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert not (sysfs / "can_motor").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls
    assert "motor bus" not in res.stdout


def test_two_silent_adapters_with_motors_on_vcans_still_fail(tmp_path: Path) -> None:
    # two adapters and no IMU traffic: still cannot tell which one is the IMU bus
    sysfs = make_sysfs(tmp_path, {"can1": "gs_usb", "can2": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="", motor_vcans=VCANS)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "IMU not heard on any adapter" in res.stdout
    assert not any("listen-only off" in c for c in calls)
    assert calls[-1].endswith(" down")


def test_running_motor_bus_is_kept_and_second_adapter_is_imu_with_vcans(tmp_path: Path) -> None:
    # a gs_usb motor bus already up is left alone even though MOTOR_CAN_INTERFACES is set; the other adapter hears the IMU
    sysfs = make_sysfs(tmp_path, {"can_motor": "gs_usb", "can2": "gs_usb"}, hears={"can2"}, up={"can_motor"})
    res, calls = run(tmp_path, sysfs, motor="can_motor", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert not _touches(calls, "can_motor")
    assert "ip link set can2 name can_imu" not in calls  # rename uses the temp name first
    assert (sysfs / "can_imu" / "hears_imu").exists()
    assert "ip link set can_imu type can bitrate 500000 listen-only off" in calls


# on-board IMU bus: an existing CAN name that is not gs_usb (can0 = mttcan), the HI14 on the AAEON IPC since 2026-10-14

ONBOARD_SETUP = [
    "ip link set can0 down",
    "ip link set can0 type can bitrate 500000 restart-ms 100 listen-only off",
    "ip link set can0 up",
]


def _set_bitrate(sysfs: Path, name: str, rate: int) -> None:
    (sysfs / name / "bitrate").write_text(f"{rate}\n")


def _link_set(calls: list[str], name: str) -> list[str]:
    return [c for c in calls if c.startswith(f"ip link set {name} ")]


def test_onboard_imu_up_at_imu_rate_is_left_untouched(tmp_path: Path) -> None:
    # already up at 500 kbit/s (a running driver may own it): nothing is set, probed or sent
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan"}, hears=set(), up={"can0"})
    _set_bitrate(sysfs, "can0", 500000)
    res, calls = run(tmp_path, sysfs, motor="", imu="can0", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert not any(c.startswith("ip link set") for c in calls)
    assert not any(c.startswith("candump") for c in calls)
    assert "dexmart-can: can0 (on-board) already up at 500000, left untouched" in res.stdout


def test_onboard_imu_down_is_set_up_at_imu_rate_without_listen_only(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="", imu="can0", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert _link_set(calls, "can0") == ONBOARD_SETUP
    assert not any("listen-only on" in c for c in calls)
    assert "dexmart-can: can0 (on-board) up at 500000" in res.stdout


def test_onboard_imu_up_at_other_bitrate_is_reconfigured(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan"}, hears=set(), up={"can0"})
    _set_bitrate(sysfs, "can0", 1000000)
    res, calls = run(tmp_path, sysfs, motor="", imu="can0", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert _link_set(calls, "can0") == ONBOARD_SETUP
    assert "dexmart-can: can0 (on-board) up at 500000" in res.stdout


def test_onboard_ip_failure_exits_1_and_gs_usb_adapters_are_untouched(tmp_path: Path) -> None:
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan", "can1": "gs_usb"}, hears=set())
    (sysfs / "can0" / "set_fails").write_text("")
    res, calls = run(tmp_path, sysfs, motor="can_motor", imu="can0")
    assert res.returncode == 1, res.stdout + res.stderr
    assert "dexmart-can: can0 (on-board): down failed" in res.stdout
    assert not _touches(calls, "can1")
    assert not any(c.startswith("candump") for c in calls)
    assert (sysfs / "can1").is_dir()


def test_onboard_imu_with_single_gs_usb_as_motor_bus(tmp_path: Path) -> None:
    # IMU on the on-board can0, MOTOR on the only gs_usb adapter: no IMU hearing is needed, the adapter is the motor bus
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan", "can1": "gs_usb"}, hears=set())
    res, calls = run(tmp_path, sysfs, motor="can_motor", imu="can0")
    assert res.returncode == 0, res.stdout + res.stderr
    assert _link_set(calls, "can0") == ONBOARD_SETUP
    assert "dexmart-can: can0 (on-board) up at 500000" in res.stdout
    assert "IMU not heard" not in res.stdout
    assert "ip link set can_motor type can bitrate 1000000 listen-only off" in calls


def test_onboard_imu_up_at_imu_rate_but_listen_only_is_reset(tmp_path: Path) -> None:
    # up at 500 kbit/s but listen-only (no ACK, no TX): not a usable bus, so it is reset and set up without listen-only
    sysfs = make_sysfs(tmp_path, {"can0": "mttcan"}, hears=set(), up={"can0"})
    _set_bitrate(sysfs, "can0", 500000)
    (sysfs / "can0" / "listen_only").write_text("")
    res, calls = run(tmp_path, sysfs, motor="", imu="can0", motor_vcans=VCANS)
    assert res.returncode == 0, res.stdout + res.stderr
    assert calls.count("ip -details link show can0") == 1
    assert _link_set(calls, "can0") == ONBOARD_SETUP
    assert "left untouched" not in res.stdout
    assert "dexmart-can: can0 (on-board) up at 500000" in res.stdout


def test_vcan_without_device_link_is_never_touched(tmp_path: Path) -> None:
    # a vcan is type 280 but has no device link: it is not an on-board bus, so it is never set, probed or renamed
    sysfs = make_sysfs(tmp_path, {}, hears=set())
    d = sysfs / "vcan01"
    d.mkdir()
    (d / "type").write_text("280\n")
    (d / "flags").write_text("0x41\n")
    res, calls = run(tmp_path, sysfs, motor="", imu="vcan01", motor_vcans=VCANS)
    assert res.returncode == 1, res.stdout + res.stderr
    assert "(on-board)" not in res.stdout
    assert not _touches(calls, "vcan01")
