"""Read-only Linux SocketCAN interface inspection used by Raw MIT tools."""

from __future__ import annotations

from dataclasses import dataclass
import json
import os
import subprocess

from .socketcan_transport import SocketCANTransport


class CLIError(RuntimeError):
    """Raised for unavailable interfaces or incomplete hardware confirmations."""


@dataclass(frozen=True)
class InterfaceStatus:
    channel: str
    operstate: str
    bitrate: int | None
    listen_only: bool | None = None
    can_state: str | None = None
    rx_packets: int | None = None
    tx_packets: int | None = None
    rx_errors: int | None = None
    tx_errors: int | None = None
    rx_dropped: int | None = None
    tx_dropped: int | None = None
    bus_error_count: int | None = None
    # CAN controller state-change counters (iproute2 `info_xstats`); None when the driver reports none.
    error_passive_count: int | None = None
    bus_off_count: int | None = None
    restarts: int | None = None
    # Virtual CAN (vcan/vxcan): no bitrate, controller state or listen-only flag; operstate is "UP" only when admin-up.
    virtual: bool = False


def parse_interface_status(channel: str, output: str) -> InterfaceStatus:
    """Parse one ``ip -json -details link`` result without changing the link."""

    try:
        links = json.loads(output)
    except (TypeError, json.JSONDecodeError) as exc:
        raise CLIError("Could not parse CAN interface status from ip") from exc
    if not isinstance(links, list) or len(links) != 1 or not isinstance(links[0], dict):
        raise CLIError(f"Could not find exactly one interface named {channel}")

    link = links[0]
    link_info = link.get("linkinfo") or {}
    if link.get("ifname") != channel or link.get("link_type") != "can" or link_info.get("info_kind") not in {"can", "vcan", "vxcan"}:
        raise CLIError(f"{channel} is not a Linux SocketCAN interface")
    if link_info.get("info_kind") in {"vcan", "vxcan"}:
        return _parse_virtual_status(channel, link)

    info_data = link_info.get("info_data") or {}
    bittiming = info_data.get("bittiming") or {}
    bitrate = bittiming.get("bitrate")
    if isinstance(bitrate, bool) or not isinstance(bitrate, int) or bitrate <= 0:
        bitrate = None
    ctrlmode = info_data.get("ctrlmode")
    listen_only = None
    if isinstance(ctrlmode, list):
        listen_only = any(isinstance(mode, str) and mode.upper() == "LISTEN-ONLY" for mode in ctrlmode)
    elif isinstance(ctrlmode, str):
        listen_only = ctrlmode.upper() == "LISTEN-ONLY"
    elif isinstance(ctrlmode, dict):
        mode = ctrlmode.get("listen-only", ctrlmode.get("listen_only"))
        if isinstance(mode, bool):
            listen_only = mode
        elif isinstance(mode, str) and mode.lower() in {"on", "off", "true", "false", "1", "0"}:
            listen_only = mode.lower() in {"on", "true", "1"}
    elif isinstance(info_data.get("ctrlmode_supported"), list) and "LISTEN-ONLY" in info_data["ctrlmode_supported"]:
        # iproute2 omits ctrlmode entirely when no controller mode is enabled.
        listen_only = False
    elif "ctrlmode_supported" not in info_data and isinstance(info_data.get("bittiming_const"), dict):
        # iproute2 5.15 (Ubuntu 22.04, the IPC) prints neither ctrlmode nor ctrlmode_supported when no mode is on, and
        # ctrlmode ["LISTEN-ONLY"] when it is (checked both ways on the IPC 2026-10-08). Full CAN details without
        # ctrlmode therefore mean off; output without bittiming_const stays unknown (fail closed).
        listen_only = False
    operstate = link.get("operstate")
    if not isinstance(operstate, str):
        raise CLIError(f"Could not determine operational state for {channel}")
    state = info_data.get("state")
    can_state = state.upper() if isinstance(state, str) else None

    stats = link.get("stats64") or link.get("stats") or {}
    rx_stats = stats.get("rx") or {}
    tx_stats = stats.get("tx") or {}
    can_stats = info_data.get("can_stats") or link.get("can_stats") or {}
    # iproute2 puts the CAN controller counters (bus-errors, error-warn, error-pass, bus-off, restarts)
    # under linkinfo.info_xstats (observed on the gs_usb bench adapter, 2026-09-30).
    xstats = link_info.get("info_xstats") or {}

    def counter(*values: object) -> int | None:
        for value in values:
            if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
                return value
        return None

    bus_error_count = counter(
        xstats.get("bus_error"),
        can_stats.get("bus_error"),
        can_stats.get("bus_errors"),
        info_data.get("bus_error_count"),
        info_data.get("bus_errors"),
    )
    if bus_error_count is None:
        berr = info_data.get("berr_counter")
        if isinstance(berr, dict):
            bus_error_count = counter(berr.get("bus_error"), berr.get("bus_errors"))

    return InterfaceStatus(
        channel=channel,
        operstate=operstate,
        bitrate=bitrate,
        listen_only=listen_only,
        can_state=can_state,
        rx_packets=counter(rx_stats.get("packets"), stats.get("rx_packets")),
        tx_packets=counter(tx_stats.get("packets"), stats.get("tx_packets")),
        rx_errors=counter(rx_stats.get("errors"), stats.get("rx_errors")),
        tx_errors=counter(tx_stats.get("errors"), stats.get("tx_errors")),
        rx_dropped=counter(rx_stats.get("dropped"), stats.get("rx_dropped")),
        tx_dropped=counter(tx_stats.get("dropped"), stats.get("tx_dropped")),
        bus_error_count=bus_error_count,
        error_passive_count=counter(xstats.get("error_passive")),
        bus_off_count=counter(xstats.get("bus_off")),
        restarts=counter(xstats.get("restarts")),
    )


def _parse_virtual_status(channel: str, link: dict) -> InterfaceStatus:
    """A vcan/vxcan has no bitrate or controller state; it counts as UP only when administratively up (flag UP)."""

    operstate = link.get("operstate")
    if not isinstance(operstate, str):
        raise CLIError(f"Could not determine operational state for {channel}")
    flags = link.get("flags")
    if isinstance(flags, list) and "UP" in flags:
        operstate = "UP"
    return InterfaceStatus(channel=channel, operstate=operstate, bitrate=None, listen_only=None, can_state=None,
                           virtual=True)


IP_TIMEOUT_SEC = 2.0


def interface_exists(channel: str) -> bool:
    """True when the kernel has a network interface named ``channel`` (sysfs check; nothing is changed)."""

    return os.path.exists(f"/sys/class/net/{channel}")


def inspect_interface(channel: str) -> InterfaceStatus:
    """Read the current SocketCAN interface state with ``ip``."""

    SocketCANTransport(channel)
    try:
        result = subprocess.run(
            ["ip", "-json", "-details", "-statistics", "link", "show", "dev", channel],
            check=False,
            capture_output=True,
            text=True,
            timeout=IP_TIMEOUT_SEC,  # the driver polls this from its executor; a hung ip must not hang the service callbacks
        )
    except subprocess.TimeoutExpired as exc:
        raise CLIError(f"ip did not answer within {IP_TIMEOUT_SEC} s while inspecting the CAN interface") from exc
    except OSError as exc:
        raise CLIError("Could not run ip to inspect the CAN interface") from exc
    if result.returncode != 0:
        detail = result.stderr.strip() or f"ip exited with status {result.returncode}"
        raise CLIError(f"Could not inspect {channel}: {detail}")
    return parse_interface_status(channel, result.stdout)


def require_ready_interface(status: InterfaceStatus, confirmed_bitrate: int) -> None:
    if status.operstate != "UP":
        raise CLIError(f"{status.channel} is {status.operstate}; configure it only after bitrate is verified")
    if status.bitrate is None:
        raise CLIError(f"{status.channel} has no active bitrate")
    if status.bitrate != confirmed_bitrate:
        raise CLIError(
            f"{status.channel} bitrate is {status.bitrate}, not the confirmed {confirmed_bitrate} bit/s"
        )


def require_transmit_ready_interface(status: InterfaceStatus, confirmed_bitrate: int) -> None:
    require_ready_interface(status, confirmed_bitrate)
    if status.listen_only is True:
        raise CLIError(f"{status.channel} is in hardware listen-only mode; CAN transmission is disabled")
    if status.listen_only is not False:
        raise CLIError(f"{status.channel} hardware listen-only state is unknown; refusing CAN transmission")
