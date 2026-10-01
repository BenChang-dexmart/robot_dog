"""Offline tests for the read-only SDO preflight on an arbitrary confirmed node.

A fake drive answers SDO uploads; nothing here touches CAN or a real drive.
"""

from __future__ import annotations

import io
import json
import types

import pytest

from can_control.drive_ranges import DriveRangeError, load_preflight
from can_control.interface_status import CLIError
from can_control import node6_cli
from can_control.sdo_preflight import EXTRA_PARAMETERS, PARAMETERS, SDOPreflightError, run_preflight
from can_control.socketcan_transport import CANFrame, TxSubmission

KNOWN_IDENTITY = {0x1008: b"01-OMS2C-N015RE", 0x1009: b"02", 0x100A: b"OMS2MD1V100b 2026070210T11"}
EXTRA_DEFAULTS = {"01-04": 4188, "01-12": 1, "03-05": 500, "05-30": 1}
OTHER_IDENTITY = {0x1008: b"01-OMS2C-HIPXXX", 0x1009: b"02", 0x100A: b"OMS2MD1V100b 2026070210T11"}


class FakeDrive:
    """Answers SDO uploads for one node; records every transmitted frame."""

    def __init__(self, node: int, params: dict[str, int], identity=KNOWN_IDENTITY,
                 reply_id: int | None = None, missing: tuple[str, ...] = (),
                 silent: tuple[str, ...] = ()) -> None:
        self.node = node
        self.reply_id = 0x580 + node if reply_id is None else reply_id
        self.sent: list[tuple[int, bytes]] = []
        self.rx: list[CANFrame] = []
        self.objects: dict[tuple[int, int], bytes] = {(i, 0): v for i, v in identity.items()}
        for name, index, sub in PARAMETERS + EXTRA_PARAMETERS:
            if name in missing:
                continue
            self.objects[(index, sub)] = params.get(name, EXTRA_DEFAULTS.get(name, 0)).to_bytes(2, "little")
        self.silent = {(i, s_) for n, i, s_ in EXTRA_PARAMETERS if n in silent}
        self._segments: list[bytes] = []
        self._toggle = 0

    def _frame(self, data: bytes) -> CANFrame:
        return CANFrame(channel="fake", arbitration_id=self.reply_id, is_extended_id=False,
                        is_remote_frame=False, is_error_frame=False, is_fd=False,
                        bitrate_switch=False, error_state_indicator=False, dlc=8,
                        data=data, timestamp=0.0, received_monotonic_ns=0)

    def send(self, arbitration_id: int, payload: bytes) -> TxSubmission:
        self.sent.append((arbitration_id, payload))
        cmd = payload[0]
        if cmd == 0x40:
            index = int.from_bytes(payload[1:3], "little")
            sub = payload[3]
            key = payload[1:4]
            if (index, sub) in self.silent:
                return TxSubmission(channel="fake", arbitration_id=arbitration_id, is_extended_id=False,
                                    is_fd=False, dlc=len(payload), data=payload, submitted_monotonic_ns=1)
            if (index, sub) not in self.objects:
                self.rx.append(self._frame(bytes([0x80]) + key + (0x06020000).to_bytes(4, "little")))
                return TxSubmission(channel="fake", arbitration_id=arbitration_id, is_extended_id=False,
                                    is_fd=False, dlc=len(payload), data=payload, submitted_monotonic_ns=1)
            value = self.objects[(index, sub)]
            if len(value) <= 4:
                head = 0x40 | ((4 - len(value)) << 2) | 0x03
                self.rx.append(self._frame(bytes([head]) + key + value.ljust(4, b"\0")))
            else:
                self.rx.append(self._frame(bytes([0x41]) + key + len(value).to_bytes(4, "little")))
                self._segments = [value[i:i + 7] for i in range(0, len(value), 7)]
                self._toggle = 0
        elif cmd & 0xE0 == 0x60:
            chunk = self._segments.pop(0)
            last = not self._segments
            head = (self._toggle << 4) | ((7 - len(chunk)) << 1) | int(last)
            self.rx.append(self._frame(bytes([head]) + chunk.ljust(7, b"\0")))
            self._toggle ^= 1
        return TxSubmission(channel="fake", arbitration_id=arbitration_id, is_extended_id=False,
                            is_fd=False, dlc=len(payload), data=payload, submitted_monotonic_ns=1)

    def receive(self, timeout: float | None = 0.0) -> CANFrame | None:
        return self.rx.pop(0) if self.rx else None


def params(node: int, **over: int) -> dict[str, int]:
    base = {"01-11": 6, "01-29": 0, "01-30": 0, "01-31": 910, "07-23": 0, "07-24": 0,
            "07-25": 0, "09-19": node, "09-22": 4, "09-32": 1}
    base.update(over)
    return base


def test_node4_uses_0x604_and_reads_ranges():
    drive = FakeDrive(4, params(4))
    result = run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)
    assert {can_id for can_id, _ in drive.sent} == {0x604}
    assert result["parameters"]["09-19"] == 4
    assert result["parameters"]["07-23"] == 0
    assert result["mode"] == "MIT"


def test_default_node_is_still_6():
    drive = FakeDrive(6, params(6, **{"07-23": 32, "07-25": 600}))
    result = run_preflight(drive, io.StringIO(), timeout=0.2)
    assert {can_id for can_id, _ in drive.sent} == {0x606}
    assert result["parameters"]["07-23"] == 32


def test_response_from_another_node_is_rejected():
    drive = FakeDrive(4, params(4), reply_id=0x585)
    with pytest.raises(SDOPreflightError, match="wrong node"):
        run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)


def test_09_19_must_equal_confirmed_node():
    drive = FakeDrive(4, params(4, **{"09-19": 5}))
    with pytest.raises(SDOPreflightError, match="09-19 reports Node 5, expected Node 4"):
        run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)


def test_can_route_and_bitrate_still_checked():
    drive = FakeDrive(4, params(4, **{"09-22": 3}))
    with pytest.raises(SDOPreflightError, match="1 Mbps"):
        run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)


def test_unknown_identity_aborts_by_default():
    drive = FakeDrive(4, params(4), identity=OTHER_IDENTITY)
    with pytest.raises(SDOPreflightError, match="unexpected bench drive identity"):
        run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)


def test_unknown_identity_passes_only_with_explicit_override_and_is_recorded():
    drive = FakeDrive(4, params(4), identity=OTHER_IDENTITY)
    log = io.StringIO()
    result = run_preflight(drive, log, timeout=0.2, node_id=4, allow_unknown_identity=True)
    assert result["identity"]["device"] == "01-OMS2C-HIPXXX"
    assert result["identity_override"] is True
    assert "IDENTITY_OVERRIDE" in log.getvalue()


def test_only_upload_requests_are_ever_sent():
    drive = FakeDrive(4, params(4))
    run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)
    assert drive.sent
    for _, payload in drive.sent:
        assert payload[0] == 0x40 or payload[0] & 0xE0 == 0x60  # upload / upload segment only
        assert len(payload) == 8


def test_run_preflight_rejects_node_out_of_range():
    for bad in (0, 16, -1):
        with pytest.raises(SDOPreflightError, match="node"):
            run_preflight(FakeDrive(4, params(4)), io.StringIO(), timeout=0.2, node_id=bad)


def _evidence(tmp_path, node: int, identity=KNOWN_IDENTITY, override: bool = False, **over: int):
    drive = FakeDrive(node, params(node, **over), identity=identity)
    log = io.StringIO()
    run_preflight(drive, log, timeout=0.2, node_id=node, allow_unknown_identity=override)
    path = tmp_path / f"pre{node}.jsonl"
    path.write_text(log.getvalue(), encoding="utf-8")
    return path


def test_load_preflight_default_node_6_rejects_other_node(tmp_path):
    path = _evidence(tmp_path, 4)
    with pytest.raises(DriveRangeError):
        load_preflight(path)


def test_load_preflight_with_expected_node(tmp_path):
    path = _evidence(tmp_path, 4, **{"07-23": 0, "07-25": 0})
    limits, mode = load_preflight(path, expected_node=4)
    assert limits.p == (-12.5, 12.5) and limits.tff == (-18.0, 18.0) and mode == 6


def test_load_preflight_wrong_expected_node(tmp_path):
    path = _evidence(tmp_path, 4)
    with pytest.raises(DriveRangeError):
        load_preflight(path, expected_node=7)


def test_load_preflight_unknown_identity_only_with_recorded_override(tmp_path):
    overridden = _evidence(tmp_path, 4, identity=OTHER_IDENTITY, override=True)
    assert load_preflight(overridden, expected_node=4)[1] == 6
    # A forged file that lacks the override marker must still be refused.
    records = [json.loads(line) for line in overridden.read_text(encoding="utf-8").splitlines()]
    records[-1].pop("identity_override")
    forged = tmp_path / "forged.jsonl"
    forged.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")
    with pytest.raises(DriveRangeError):
        load_preflight(forged, expected_node=4)


def test_cli_preflight_accepts_nodes_1_to_15_only():
    for ok in (1, 4, 10, 15):
        node6_cli._require_preflight_node(ok)
    for bad in (0, 16, -3):
        with pytest.raises(CLIError):
            node6_cli._require_preflight_node(bad)


def test_cli_parser_exposes_override_flag_default_off():
    args = node6_cli.build_parser().parse_args(
        ["preflight", "--channel", "can0", "--confirm-bitrate", "1000000",
         "--confirm-node-id", "4", "--output", "x.jsonl"])
    assert args.confirm_node_id == 4 and args.allow_unknown_identity is False


def test_special_command_stays_node_6_only():
    args = types.SimpleNamespace(confirm_node_id=4, confirm_bitrate=1_000_000, confirm_mode_mit=True,
                                 fixture_secured=True, other_can_senders_stopped=True,
                                 enable_target_behavior_confirmed=True)
    with pytest.raises(CLIError, match="Node 6"):
        node6_cli._validate_special_confirmations(args)


def test_extra_parameters_are_read_and_reported():
    drive = FakeDrive(4, params(4))
    result = run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)
    assert result["extra_parameters"] == {"01-04": 4188, "01-12": 1, "03-05": 500, "05-30": 1}
    assert "extra_unavailable" not in result


def test_missing_extra_parameter_does_not_fail_required_ranges():
    drive = FakeDrive(4, params(4, **{"07-23": 32}), missing=("01-12",))
    log = io.StringIO()
    result = run_preflight(drive, log, timeout=0.2, node_id=4)
    assert result["parameters"]["07-23"] == 32
    assert result["extra_parameters"] == {"01-04": 4188}
    assert result["extra_unavailable"] == ["01-12", "03-05", "05-30"]
    assert "PARAMETER_UNAVAILABLE" in log.getvalue() and "PREFLIGHT_PASS" in log.getvalue()


def test_extra_parameter_timeout_does_not_fail_required_ranges():
    drive = FakeDrive(4, params(4), silent=("03-05",))
    result = run_preflight(drive, io.StringIO(), timeout=0.05, node_id=4)
    assert result["parameters"]["09-19"] == 4
    assert result["extra_unavailable"] == ["03-05", "05-30"]


def test_extra_parameters_never_swallow_a_wrong_node_response():
    class WrongNodeOnFirstExtra(FakeDrive):
        """Answers everything correctly, except the first extra read (01-04) comes from node 5."""

        def send(self, arbitration_id, payload):
            receipt = super().send(arbitration_id, payload)
            if payload[0] == 0x40 and payload[1:4] == bytes([0x01, 0x30, 0x04]):
                self.rx.clear()
                self.reply_id = 0x585
                self.rx.append(self._frame(bytes(8)))
            return receipt

    drive = WrongNodeOnFirstExtra(4, params(4))
    with pytest.raises(SDOPreflightError, match="wrong node"):
        run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)


def test_extra_parameters_are_only_upload_reads():
    drive = FakeDrive(4, params(4))
    run_preflight(drive, io.StringIO(), timeout=0.2, node_id=4)
    uploads = [p for _, p in drive.sent if p[0] == 0x40]
    assert len(uploads) == 3 + len(PARAMETERS) + len(EXTRA_PARAMETERS)
    assert all(p[0] == 0x40 or p[0] & 0xE0 == 0x60 for _, p in drive.sent)
