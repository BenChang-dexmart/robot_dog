"""Offline tests for the pure Raw MIT codec (no CAN, no hardware).

The 7F FF 81 F0 00 33 37 FF vector is the Motor 6 regression vector (p=0, v=+1 rad/s, Kp=0, Kd=1, tau_ff=0)
of the 2026-09-24 manual bench test, encoded with the vendor MIT-mode formula. The vendor document's own
example 1 (p=0, v=5 rad/s, Kp=0, Kd=1, tau=0) encodes to 7F FF 89 D0 00 33 37 FF.
"""

from __future__ import annotations

import math

import pytest

from can_control.mit_codec import (
    DEFAULT_LIMITS,
    MITCodecError,
    MITCommand,
    MITLimits,
    SpecialCommand,
    decode_feedback,
    encode_mit_command,
    float_to_uint,
    pack_control,
    pack_special_command,
    uint_to_float,
)


def test_documented_regression_vector():
    assert encode_mit_command(0.0, 1.0, 0.0, 1.0, 0.0).hex(" ").upper() == "7F FF 81 F0 00 33 37 FF"
    assert encode_mit_command(0.0, 5.0, 0.0, 1.0, 0.0).hex(" ").upper() == "7F FF 89 D0 00 33 37 FF"   # vendor example 1


def test_special_payloads_are_the_documented_bytes():
    assert pack_special_command(6, SpecialCommand.ENTER_MOTOR_MODE).hex() == "ff" * 7 + "fc"
    assert pack_special_command(6, SpecialCommand.EXIT_MOTOR_MODE).hex() == "ff" * 7 + "fd"
    assert pack_special_command(6, SpecialCommand.SET_ZERO).hex() == "ff" * 7 + "fe"


@pytest.mark.parametrize("bits", [12, 16])
@pytest.mark.parametrize("low,high", [(-12.5, 12.5), (-3.2, 3.2), (-65.0, 65.0)])
def test_quantize_round_trip_is_within_one_step(bits, low, high):
    step = (high - low) / ((1 << bits) - 1)
    for k in range(0, 41):
        x = low + (high - low) * k / 40
        assert abs(uint_to_float(float_to_uint(x, low, high, bits), low, high, bits) - x) <= step + 1e-12


def test_bounds_map_to_extreme_codes_and_nothing_is_clamped():
    assert float_to_uint(-3.2, -3.2, 3.2, 16) == 0
    assert float_to_uint(3.2, -3.2, 3.2, 16) == 0xFFFF
    for bad in (3.2000001, -3.2000001):
        with pytest.raises(MITCodecError):
            float_to_uint(bad, -3.2, 3.2, 16)


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf, True, "1.0", None])
def test_non_finite_and_non_numeric_values_are_rejected(bad):
    with pytest.raises(MITCodecError):
        pack_control(MITCommand(p=bad, v=0.0, kp=0.0, kd=0.0, tff=0.0))


def test_per_drive_limits_change_the_encoding_and_reject_what_only_the_default_allows():
    narrow = MITLimits(p=(-3.2, 3.2), v=(-65.0, 65.0), kp=DEFAULT_LIMITS.kp, kd=DEFAULT_LIMITS.kd, tff=(-60.0, 60.0))
    assert pack_control(MITCommand(p=1.0, v=0.0, kp=0.0, kd=0.0, tff=0.0), limits=narrow) != \
        pack_control(MITCommand(p=1.0, v=0.0, kp=0.0, kd=0.0, tff=0.0))
    with pytest.raises(MITCodecError):
        pack_control(MITCommand(p=5.0, v=0.0, kp=0.0, kd=0.0, tff=0.0), limits=narrow)


def test_control_payload_that_collides_with_a_special_command_is_refused():
    lim = DEFAULT_LIMITS
    # Every field at its top code except tau_ff = 0xFFC would be FF..FC (Enter Motor Mode).
    tff = lim.tff[0] + (4092.5 / 4095.0) * (lim.tff[1] - lim.tff[0])
    with pytest.raises(MITCodecError, match="reserved"):
        pack_control(MITCommand(p=lim.p[1], v=lim.v[1], kp=lim.kp[1], kd=lim.kd[1], tff=tff))


def _feedback_frame(motor_id: int, *, error: int = 0, p_raw: int = 0x8000, v_raw: int = 0x7FF, t_raw: int = 0x7FF):
    return bytes([
        (error << 4) | (motor_id & 0x0F), p_raw >> 8, p_raw & 0xFF, v_raw >> 4,
        ((v_raw & 0x0F) << 4) | (t_raw >> 8), t_raw & 0xFF, 40, 34,
    ])


def test_feedback_decodes_error_nibble_and_uses_the_arbitration_id():
    fb = decode_feedback(0x16, _feedback_frame(6, error=0xD))
    assert fb.motor_id == 6 and fb.error_code == 0xD


@pytest.mark.parametrize("kwargs", [
    dict(is_extended_id=True), dict(is_remote_frame=True), dict(is_error_frame=True), dict(is_fd=True),
])
def test_feedback_rejects_non_classic_data_frames(kwargs):
    with pytest.raises(MITCodecError):
        decode_feedback(0x16, _feedback_frame(6), **kwargs)


def test_feedback_rejects_wrong_length_node_mismatch_and_high_ids():
    with pytest.raises(MITCodecError):
        decode_feedback(0x16, _feedback_frame(6)[:7])
    with pytest.raises(MITCodecError, match="node nibble"):
        decode_feedback(0x16, _feedback_frame(5))
    with pytest.raises(MITCodecError):
        decode_feedback(0x10 + 0x21, _feedback_frame(0x21))
