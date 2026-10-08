"""Offline tests of the HMI operation log and the MotorStatus -> view-model boundary."""

import json
from types import SimpleNamespace

import pytest

from can_control.hmi.model import status_from_msg
from can_control.hmi.oplog import OpLog


def test_oplog_writes_one_json_line_per_event(tmp_path):
    log = OpLog(tmp_path / "logs", source="MOCK", now=lambda: 1_790_000_000.123)
    assert log.write({"event": "reply", "t": 5.0, "joint": "FR_calf", "message": "software E-stop is latched"})
    assert log.write({"event": "estop", "message": "軟體急停"})
    lines = log.path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2 and log.path.name.endswith(".jsonl")
    first = json.loads(lines[0])
    assert first["message"] == "software E-stop is latched" and first["source"] == "MOCK" and "t" not in first
    assert json.loads(lines[1])["message"] == "軟體急停"


def test_oplog_failure_is_reported_not_raised(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    log = OpLog(blocker / "sub")
    assert log.write({"event": "x"}) is False
    assert log.error


def _motor(**over):
    m = dict(slot_index=6, joint_name="FR_calf", motor_id=6, assigned=True, enabled_in_config=True,
             safety_limits_configured=False, min_position=0.0, max_position=0.0, max_velocity=0.0, max_torque=0.0,
             max_kp=0.0, max_kd=0.0, state="OFFLINE", online=False, feedback_valid=False, feedback_stale=False,
             feedback_age_sec=0.0, position_delta_rad=0.0, position_rad=0.0, velocity_rad_s=0.0, torque_nm=0.0,
             mos_temp_raw=0, motor_temp_raw=0, error_code=0, error_text="Unknown", fault_latched=False,
             requested_enable=False, actual_enable_known=False, actual_enabled=False, mode=0, target_position=0.0,
             target_velocity=0.0, target_kp=0.0, target_kd=0.0, target_torque_ff=0.0,
             mapping_confirmed=False, frame_active=False, direction=0, zero_offset=0.0)
    m.update(over)
    return SimpleNamespace(**m)


def _array(motors):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=500_000_000)),
                           backend="MOCK", bus_interface="", tx_policy="RX_ONLY", interface_operstate="MOCK",
                           bus_state="MOCK", bitrate=0, interface_rx_packets=0, interface_tx_packets=0,
                           bus_error_count=0, tx_authorized=False, estop_latched=False, scheduler_running=True,
                           configured_count=0, online_count=0, fault_count=0, rx_rate_hz=0.0, tx_rate_hz=0.0,
                           rx_total=0, tx_total=0, rx_errors=0, tx_errors=0, rx_dropped=0, tx_dropped=0, motors=motors)


def test_zero_placeholders_become_none():
    s = status_from_msg(_array([_motor(), _motor(slot_index=5, joint_name="FR_thigh", motor_id=0, assigned=False)]),
                        received=1.0)
    calf, thigh = s.motors["FR_calf_joint"], s.motors["FR_thigh_joint"]
    assert calf.position is None and calf.velocity is None and calf.max_velocity is None and calf.min_position is None
    assert calf.target_position is None and calf.mos_temp_raw is None and calf.feedback_age is None
    assert thigh.motor_id is None and s.bitrate is None and s.stamp == pytest.approx(10.5)


def test_valid_values_pass_through_and_detected_ids_are_separate():
    s = status_from_msg(_array([
        _motor(safety_limits_configured=True, min_position=-1.02, max_position=0.29, max_velocity=1.0, max_kp=20.0,
               max_kd=2.0, max_torque=3.0, online=True, feedback_valid=True, position_rad=-0.4, mode=1,
               target_position=-0.3, target_kp=2.9, target_kd=1.0),
        _motor(slot_index=0, joint_name="Detected motor", motor_id=3, assigned=False, online=True,
               feedback_valid=True, position_rad=1.1)]), received=1.0)
    calf = s.motors["FR_calf_joint"]
    assert calf.fresh and calf.position == -0.4 and calf.min_position == -1.02 and calf.target_kp == 2.9
    assert [d.motor_id for d in s.detected] == [3]


def test_real_message_classes_convert():
    msg_mod = pytest.importorskip("dexmart_msgs.msg")   # sourced workspace only; no node is started
    m = msg_mod.MotorStatus(slot_index=6, joint_name="FR_calf", motor_id=6, assigned=True)
    arr = msg_mod.MotorStatusArray(backend="MOCK", tx_policy="RX_ONLY", motors=[m])
    s = status_from_msg(arr, received=0.0)
    assert s.motors["FR_calf_joint"].position is None and s.motors["FR_calf_joint"].motor_id == 6


def test_ros_requests_build_from_controller_fields():
    pytest.importorskip("rclpy")
    pytest.importorskip("dexmart_msgs.srv")        # sourced workspace only; no node is created
    pytest.importorskip("PySide6")                 # hmi.live imports the GUI; absent on the IPC
    from can_control.hmi.live import POSITION, RAW_MIT, STIFFNESS
    from can_control.hmi.ros_bridge import build_request
    kp, kd = STIFFNESS["soft"]
    for mode, fields in ((POSITION, dict(position=-0.4, velocity=0.26, kp=kp, kd=kd, torque_ff=0.0)),
                         (RAW_MIT, dict(position=-0.2, velocity=0.0, kp=4.0, kd=1.5, torque_ff=0.2))):
        req = build_request("/motor/set_command", fields={"joint_name": "FR_calf", "mode": mode, **fields})
        assert req.command.joint_name == "FR_calf" and req.command.mode == mode and req.command.kp == fields["kp"]
    assert build_request("/motor/enable", joint="FR_calf", on=False).enable is False
    assert build_request("/motor/e_stop", on=True).stop is True
    assert build_request("/motor/safe_feedback_poll", on=True).enable is True
